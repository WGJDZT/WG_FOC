/*
 * bsp_wg_dual_r5_flash.c - AT32F435RGT7 1 MB 内部 Flash 双轴独立 A/B 乒乓掉电存储实现
 */

#include "bsp_wg_dual_r5_flash.h"

#include <stdbool.h>
#include <string.h>

#ifdef WG_FOC_USE_AT32F435_HAL
#include "at32f435_437.h"
#endif

#define R5_FLASH_HDR_MAGIC (0x52354E56UL) /* "R5NV" */
#define R5_FLASH_MAX_PAYLOAD (BSP_WG_R5_FLASH_SLOT_SIZE - 16U)

typedef struct {
	uint32_t magic;
	uint32_t seq;
	uint32_t payload_len;
	uint32_t crc32;
} r5_flash_hdr_t;

typedef struct {
	uint8_t axis_id;
} r5_flash_axis_ctx_t;

static r5_flash_axis_ctx_t s_axis_ctx[2] = {{0U}, {1U}};

#ifndef WG_FOC_USE_AT32F435_HAL
static uint8_t s_sim_flash[2][2][BSP_WG_R5_FLASH_SLOT_SIZE];
static uint8_t s_sim_iap[BSP_WG_R5_IAP_SIM_SIZE];
static bool s_sim_inited = false;

/**
 * r5_flash_sim_ensure_init() - 首次访问时将 PC 模拟 Flash 4 槽与 IAP 区域初始化为全 0xFF 擦除态
 */
static void r5_flash_sim_ensure_init(void)
{
	if (!s_sim_inited) {
		memset(s_sim_flash, 0xFF, sizeof(s_sim_flash));
		memset(s_sim_iap, 0xFF, sizeof(s_sim_iap));
		s_sim_inited = true;
	}
}
#endif

/**
 * r5_flash_crc32() - 按 IEEE 802.3 多项式 0xEDB88320 计算槽位头部与载荷 CRC32
 * @hdr: 槽位头部指针（覆盖前 12 字节 magic/seq/payload_len）
 * @payload: 载荷字节数组指针
 * @len: 载荷字节数
 *
 * Return: 32 位 CRC 校验值
 */
static uint32_t r5_flash_crc32(const r5_flash_hdr_t *hdr, const uint8_t *payload, size_t len)
{
	uint32_t crc = 0xFFFFFFFFUL;
	const uint8_t *hbytes = (const uint8_t *)hdr;
	size_t i;

	for (i = 0U; i < 12U; i++) {
		uint8_t bit;

		crc ^= (uint32_t)hbytes[i];
		for (bit = 0U; bit < 8U; bit++) {
			uint32_t mask = (uint32_t)(-(int32_t)(crc & 1UL));

			crc = (crc >> 1U) ^ (0xEDB88320UL & mask);
		}
	}
	for (i = 0U; i < len; i++) {
		uint8_t bit;

		crc ^= (uint32_t)payload[i];
		for (bit = 0U; bit < 8U; bit++) {
			uint32_t mask = (uint32_t)(-(int32_t)(crc & 1UL));

			crc = (crc >> 1U) ^ (0xEDB88320UL & mask);
		}
	}
	return ~crc;
}

/**
 * r5_flash_slot_addr() - 返回指定轴、指定槽位在 AT32F435 内部 Flash 中的物理基地址
 * @axis: 轴索引（0/1）
 * @slot: 槽位编号（0/1）
 *
 * Return: 物理 Flash 起始地址
 */
static uint32_t r5_flash_slot_addr(uint8_t axis, uint8_t slot)
{
	if (axis == 0U)
		return (slot == 0U) ? BSP_WG_R5_FLASH_AXIS_A_SLOT0 : BSP_WG_R5_FLASH_AXIS_A_SLOT1;
	return (slot == 0U) ? BSP_WG_R5_FLASH_AXIS_B_SLOT0 : BSP_WG_R5_FLASH_AXIS_B_SLOT1;
}

/**
 * r5_flash_slot_ptr() - 获取指定轴、指定槽位的只读内存映射基址
 * @axis: 轴索引（0/1）
 * @slot: 槽位编号（0/1）
 *
 * Return: 只读字节指针
 */
static const uint8_t *r5_flash_slot_ptr(uint8_t axis, uint8_t slot)
{
#ifdef WG_FOC_USE_AT32F435_HAL
	return (const uint8_t *)(uintptr_t)r5_flash_slot_addr(axis, slot);
#else
	r5_flash_sim_ensure_init();
	return s_sim_flash[axis & 1U][slot & 1U];
#endif
}

/**
 * r5_flash_validate_slot() - 校验单个槽位的魔数、载荷长度与 IEEE CRC32
 * @axis: 轴索引（0/1）
 * @slot: 槽位编号（0/1）
 * @expected_len: 期望载荷长度（0 表示接受任意合法非零长度）
 * @hdr_out: 可选输出解析后的槽位头部指针
 *
 * Return: 槽位完整有效返回 true，空白或损坏返回 false
 */
static bool r5_flash_validate_slot(uint8_t axis, uint8_t slot, size_t expected_len,
				   r5_flash_hdr_t *hdr_out)
{
	const uint8_t *base = r5_flash_slot_ptr(axis, slot);
	r5_flash_hdr_t hdr;
	uint32_t calc;

	memcpy(&hdr, base, sizeof(hdr));
	if (hdr.magic != R5_FLASH_HDR_MAGIC)
		return false;
	if (hdr.payload_len == 0U || hdr.payload_len > R5_FLASH_MAX_PAYLOAD)
		return false;
	if (expected_len > 0U && hdr.payload_len != expected_len)
		return false;

	calc = r5_flash_crc32(&hdr, base + sizeof(hdr), hdr.payload_len);
	if (calc != hdr.crc32)
		return false;

	if (hdr_out != NULL)
		*hdr_out = hdr;
	return true;
}

/**
 * r5_flash_select_active() - 在指定轴的 A/B 两槽中选出序号最新的有效槽位
 * @axis: 轴索引（0/1）
 * @expected_len: 期望载荷字节长度（0 表示任意合法长度）
 * @seq_out: 可选输出最新序号指针
 *
 * Return: 0=Slot A, 1=Slot B, 0xFF=无有效数据
 */
static uint8_t r5_flash_select_active(uint8_t axis, size_t expected_len, uint32_t *seq_out)
{
	r5_flash_hdr_t hdr_a, hdr_b;
	bool valid_a = r5_flash_validate_slot(axis, 0U, expected_len, &hdr_a);
	bool valid_b = r5_flash_validate_slot(axis, 1U, expected_len, &hdr_b);

	if (valid_a && valid_b) {
		if ((int32_t)(hdr_b.seq - hdr_a.seq) > 0) {
			if (seq_out != NULL)
				*seq_out = hdr_b.seq;
			return 1U;
		}
		if (seq_out != NULL)
			*seq_out = hdr_a.seq;
		return 0U;
	}
	if (valid_a) {
		if (seq_out != NULL)
			*seq_out = hdr_a.seq;
		return 0U;
	}
	if (valid_b) {
		if (seq_out != NULL)
			*seq_out = hdr_b.seq;
		return 1U;
	}
	if (seq_out != NULL)
		*seq_out = 0UL;
	return 0xFFU;
}

/**
 * r5_flash_program_slot() - 擦除目标槽位扇区并按 32 位字编程写入头部与载荷，最后回读校验
 * @axis: 轴索引（0/1）
 * @slot: 目标槽位编号（0/1）
 * @hdr: 已算好 CRC32 的 16 字节头部
 * @data: 载荷字节数组指针
 * @len: 载荷长度
 *
 * Return: 擦写与回读校验均通过返回 FOC_OK，否则返回错误码
 */
static foc_err_t r5_flash_program_slot(uint8_t axis, uint8_t slot, const r5_flash_hdr_t *hdr,
				       const uint8_t *data, size_t len)
{
#ifdef WG_FOC_USE_AT32F435_HAL
	uint32_t base_addr = r5_flash_slot_addr(axis, slot);
	uint8_t slot_buf[BSP_WG_R5_FLASH_SLOT_SIZE];
	size_t total_len = sizeof(*hdr) + len;
	size_t aligned_len = (total_len + 3U) & ~(size_t)3U;
	size_t off;
	flash_status_type st;

	memset(slot_buf, 0xFF, aligned_len);
	memcpy(slot_buf, hdr, sizeof(*hdr));
	memcpy(slot_buf + sizeof(*hdr), data, len);

	flash_unlock();
	for (off = 0U; off < BSP_WG_R5_FLASH_SLOT_SIZE; off += BSP_WG_R5_FLASH_SECTOR_SIZE) {
		st = flash_sector_erase(base_addr + (uint32_t)off);
		if (st != FLASH_OPERATE_DONE) {
			flash_lock();
			return FOC_ERR_FAULT;
		}
	}

	for (off = 0U; off < aligned_len; off += 4U) {
		uint32_t word = 0xFFFFFFFFUL;

		memcpy(&word, slot_buf + off, sizeof(word));
		st = flash_word_program(base_addr + (uint32_t)off, word);
		if (st != FLASH_OPERATE_DONE) {
			flash_lock();
			return FOC_ERR_FAULT;
		}
	}
	flash_lock();
#else
	uint8_t *dst;

	(void)r5_flash_slot_addr(axis, slot);
	r5_flash_sim_ensure_init();
	dst = s_sim_flash[axis & 1U][slot & 1U];
	memset(dst, 0xFF, BSP_WG_R5_FLASH_SLOT_SIZE);
	memcpy(dst, hdr, sizeof(*hdr));
	memcpy(dst + sizeof(*hdr), data, len);
#endif
	return r5_flash_validate_slot(axis, slot, len, NULL) ? FOC_OK : FOC_ERR_CRC;
}

/**
 * r5_flash_read_cb() - foc_nv_storage_t 读取回调：从本轴最新有效槽位加载参数块
 * @ctx: r5_flash_axis_ctx_t 指针
 * @buf: 输出缓冲区指针
 * @len: 期望读取字节数
 *
 * Return: 成功返回 FOC_OK，空白或双槽均坏返回 FOC_ERR_CRC
 */
static foc_err_t r5_flash_read_cb(void *ctx, uint8_t *buf, size_t len)
{
	const r5_flash_axis_ctx_t *actx = (const r5_flash_axis_ctx_t *)ctx;
	uint8_t active;
	const uint8_t *base;

	if (actx == NULL || buf == NULL || len == 0U || len > R5_FLASH_MAX_PAYLOAD)
		return FOC_ERR_INVALID_ARG;

	active = r5_flash_select_active(actx->axis_id, len, NULL);
	if (active == 0xFFU)
		return FOC_ERR_CRC;

	base = r5_flash_slot_ptr(actx->axis_id, active);
	memcpy(buf, base + sizeof(r5_flash_hdr_t), len);
	return FOC_OK;
}

/**
 * r5_flash_write_cb() - foc_nv_storage_t 写入回调：向本轴非活动槽位执行原子乒乓写入
 * @ctx: r5_flash_axis_ctx_t 指针
 * @buf: 待持久化字节指针
 * @len: 数据字节数
 *
 * Return: 擦写与校验通过返回 FOC_OK，否则返回错误码
 */
static foc_err_t r5_flash_write_cb(void *ctx, const uint8_t *buf, size_t len)
{
	const r5_flash_axis_ctx_t *actx = (const r5_flash_axis_ctx_t *)ctx;
	uint32_t cur_seq = 0UL;
	uint8_t active;
	uint8_t target_slot;
	r5_flash_hdr_t hdr;

	if (actx == NULL || buf == NULL || len == 0U || len > R5_FLASH_MAX_PAYLOAD)
		return FOC_ERR_INVALID_ARG;

	active = r5_flash_select_active(actx->axis_id, 0U, &cur_seq);
	target_slot = (active == 0U) ? 1U : 0U;

	hdr.magic = R5_FLASH_HDR_MAGIC;
	hdr.seq = (active == 0xFFU) ? 1UL : (cur_seq + 1UL);
	hdr.payload_len = (uint32_t)len;
	hdr.crc32 = r5_flash_crc32(&hdr, buf, len);
	return r5_flash_program_slot(actx->axis_id, target_slot, &hdr, buf, len);
}

static const foc_nv_storage_ops_t k_r5_flash_ops = {
    .read = r5_flash_read_cb,
    .write = r5_flash_write_cb,
};

/**
 * bsp_wg_r5_flash_storage() - 导出指定轴 (0=轴 A, 1=轴 B) 的 A/B 乒乓 Flash 存储句柄
 * @axis: 轴索引（0/1）
 *
 * Return: 可直接赋给 foc_app_hw_t.nv_storage 的存储句柄
 */
foc_nv_storage_t bsp_wg_r5_flash_storage(uint8_t axis)
{
	foc_nv_storage_t st = {.ctx = &s_axis_ctx[axis & 1U], .ops = &k_r5_flash_ops};

	return st;
}

/**
 * bsp_wg_r5_flash_active_slot() - 查询指定轴当前活动槽位编号及单调写入序号
 * @axis: 轴索引（0/1）
 * @seq_out: 可选输出当前写入序号指针
 *
 * Return: 0=Slot A, 1=Slot B, 0xFF=无有效配置
 */
uint8_t bsp_wg_r5_flash_active_slot(uint8_t axis, uint32_t *seq_out)
{
	return r5_flash_select_active(axis & 1U, 0U, seq_out);
}

/**
 * r5_iap_range_valid() - 校验 IAP 目标区间是否严格落在主应用区 [APP_BASE, NV_BASE) 内
 * @addr: 起始物理地址
 * @len: 字节长度
 *
 * 严格禁止越界擦写 0x08000000..0x08007FFF Bootloader 区与 0x080FC000..0x080FFFFF 双轴参数区。
 *
 * Return: 区间合法返回 true，越界或整数溢出返回 false
 */
static bool r5_iap_range_valid(uint32_t addr, uint32_t len)
{
	uint32_t end_addr;
	uint32_t max_end;

	if (len == 0UL)
		return false;
	end_addr = addr + len;
	if (end_addr < addr)
		return false;
#ifdef WG_FOC_USE_AT32F435_HAL
	max_end = BSP_WG_R5_NV_BASE;
#else
	max_end = BSP_WG_R5_APP_BASE + BSP_WG_R5_IAP_SIM_SIZE;
	if (max_end > BSP_WG_R5_NV_BASE)
		max_end = BSP_WG_R5_NV_BASE;
#endif
	return (addr >= BSP_WG_R5_APP_BASE && end_addr <= max_end);
}

/**
 * bsp_wg_r5_iap_erase() - 按 2 KB 扇区安全擦除主应用区内的 IAP 目标范围
 * @addr: 起始物理地址（须落在 [BSP_WG_R5_APP_BASE, BSP_WG_R5_NV_BASE) 内）
 * @len: 待擦除字节长度
 *
 * Return: 成功返回 FOC_OK，越界/保护区返回 FOC_ERR_INVALID_ARG，硬件失败返回 FOC_ERR_FAULT
 */
foc_err_t bsp_wg_r5_iap_erase(uint32_t addr, uint32_t len)
{
	if (!r5_iap_range_valid(addr, len))
		return FOC_ERR_INVALID_ARG;

#ifdef WG_FOC_USE_AT32F435_HAL
	{
		uint32_t sector_mask = (uint32_t)(BSP_WG_R5_FLASH_SECTOR_SIZE - 1U);
		uint32_t cur = addr & ~sector_mask;
		uint32_t end = addr + len;

		if (cur < BSP_WG_R5_APP_BASE || end > BSP_WG_R5_NV_BASE)
			return FOC_ERR_INVALID_ARG;
		flash_unlock();
		while (cur < end) {
			if (flash_sector_erase(cur) != FLASH_OPERATE_DONE) {
				flash_lock();
				return FOC_ERR_FAULT;
			}
			cur += (uint32_t)BSP_WG_R5_FLASH_SECTOR_SIZE;
		}
		flash_lock();
		return FOC_OK;
	}
#else
	{
		uint32_t sector_mask = (uint32_t)(BSP_WG_R5_FLASH_SECTOR_SIZE - 1U);
		uint32_t off_start = (addr - BSP_WG_R5_APP_BASE) & ~sector_mask;
		uint32_t off_end = ((addr - BSP_WG_R5_APP_BASE) + len + sector_mask) & ~sector_mask;

		r5_flash_sim_ensure_init();
		if (off_end > BSP_WG_R5_IAP_SIM_SIZE)
			off_end = BSP_WG_R5_IAP_SIM_SIZE;
		memset(&s_sim_iap[off_start], 0xFF, (size_t)(off_end - off_start));
		return FOC_OK;
	}
#endif
}

/**
 * bsp_wg_r5_iap_write() - 向主应用区执行 32 位字编程并立即回读校验
 * @addr: 目标起始物理地址（须 4 字节对齐且位于 APP 分区内）
 * @data: 待写入固件字节指针
 * @len: 字节数
 *
 * Return: 写入且回读一致返回 FOC_OK，越界返回 FOC_ERR_INVALID_ARG，硬件或校验失败返回错误码
 */
foc_err_t bsp_wg_r5_iap_write(uint32_t addr, const uint8_t *data, size_t len)
{
	if (data == NULL || len == 0U || (addr & 3UL) != 0UL ||
	    !r5_iap_range_valid(addr, (uint32_t)len))
		return FOC_ERR_INVALID_ARG;

#ifdef WG_FOC_USE_AT32F435_HAL
	{
		size_t off = 0U;

		flash_unlock();
		while (off < len) {
			uint32_t word = 0xFFFFFFFFUL;
			size_t chunk = (len - off >= 4U) ? 4U : (len - off);

			memcpy(&word, data + off, chunk);
			if (flash_word_program(addr + (uint32_t)off, word) != FLASH_OPERATE_DONE) {
				flash_lock();
				return FOC_ERR_FAULT;
			}
			off += 4U;
		}
		flash_lock();
		return (memcmp((const void *)(uintptr_t)addr, data, len) == 0) ? FOC_OK
									       : FOC_ERR_CRC;
	}
#else
	{
		uint32_t off = addr - BSP_WG_R5_APP_BASE;

		r5_flash_sim_ensure_init();
		memcpy(&s_sim_iap[off], data, len);
		return FOC_OK;
	}
#endif
}

/**
 * bsp_wg_r5_iap_read() - 从主应用区读取字节流（供端口 0x08 读取与流式 CRC16 校验使用）
 * @addr: 目标起始物理地址
 * @data: 输出缓冲区指针
 * @len: 读取字节数
 *
 * Return: 读取成功返回 FOC_OK，地址越界返回 FOC_ERR_INVALID_ARG
 */
foc_err_t bsp_wg_r5_iap_read(uint32_t addr, uint8_t *data, size_t len)
{
	if (data == NULL || len == 0U || !r5_iap_range_valid(addr, (uint32_t)len))
		return FOC_ERR_INVALID_ARG;

#ifdef WG_FOC_USE_AT32F435_HAL
	memcpy(data, (const void *)(uintptr_t)addr, len);
	return FOC_OK;
#else
	r5_flash_sim_ensure_init();
	memcpy(data, &s_sim_iap[addr - BSP_WG_R5_APP_BASE], len);
	return FOC_OK;
#endif
}

#ifndef WG_FOC_USE_AT32F435_HAL
/**
 * bsp_wg_r5_flash_sim_reset() - 重置 PC 仿真双轴 4 槽 Flash 与 64 KB IAP 模拟区为全 0xFF 擦除态
 */
void bsp_wg_r5_flash_sim_reset(void)
{
	memset(s_sim_flash, 0xFF, sizeof(s_sim_flash));
	memset(s_sim_iap, 0xFF, sizeof(s_sim_iap));
	s_sim_inited = true;
}

/**
 * bsp_wg_r5_flash_sim_corrupt_slot() - 模拟指定轴/槽位在掉电擦写瞬间损坏载荷字节
 * @axis: 轴索引（0/1）
 * @slot: 槽位编号（0/1）
 */
void bsp_wg_r5_flash_sim_corrupt_slot(uint8_t axis, uint8_t slot)
{
	r5_flash_sim_ensure_init();
	s_sim_flash[axis & 1U][slot & 1U][sizeof(r5_flash_hdr_t)] ^= 0x5AU;
}
#endif
