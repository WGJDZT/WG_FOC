/*
 * wg_cdnp.h - WG-CDNP v2 协议扩展层（能力自发现、零 RAM 稀疏 SI 寄存器、RPC、BLOB、DIAG 与多轴
 * SYNC）
 *
 * 架构说明：
 *  - 严格构建在 Duke CDBUS/KPCD L0 帧格式之上，100% 向下兼容端口 0x01/0x05/0x06/0x08/0x09
 *    与寄存器 0x0000..0x04B4；
 *  - 利用 CDNET L0 空闲功能端口 0x10..0x14 与扩展寄存器地址空间 0x0500..0x073F，零动态内存，
 *    零 mem[] 膨胀，在临界区保护下直接映射 foc_motor_t / 传感器 / 补偿 / 陷波 / 谐波PR / 黑匣子。
 */

#ifndef WG_FOC_WG_CDNP_H
#define WG_FOC_WG_CDNP_H

#include "comm/kpcd_regmap.h"
#include "comm/wg_cdnp_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 端口 0x11 RPC 异步任务状态枚举 */
#define WG_RPC_STATE_IDLE (0U)
#define WG_RPC_STATE_RUNNING (1U)
#define WG_RPC_STATE_DONE (2U)
#define WG_RPC_STATE_ERROR (3U)

/* 端口 0x10 / 0x13 固定二进制快照帧长 */
#define WG_CDNP_CAPABILITY_LEN (32U)
#define WG_CDNP_DIAG_LEN (32U)
#define WG_CDNP_BLOB_MAX_CHUNK (224U)
#define WG_CDNP_BLOB_STAGE_SIZE (256U)

/* 端口 0x11 异步任务状态查询结果 */
typedef struct {
	uint8_t task_id;      /* 当前或最近任务 ID（WG_RPC_TASK_*） */
	uint8_t state;	      /* 任务态：IDLE / RUNNING / DONE / ERROR */
	uint8_t progress_pct; /* 完成进度百分比 [0..100] */
	uint8_t err_code;     /* 错误码（0 表示无错） */
	float result[4];      /* 辨识结果（如 Rs/Ls、psi_f/Kt、J/B 等） */
} wg_cdnp_rpc_status_t;

/* 应用层向 WG-CDNP 扩展协议提供的可选回调钩子集（全部可置 NULL 安全降级） */
typedef struct {
	void *ctx;
	foc_err_t (*rpc_start)(void *ctx, uint8_t task_id, const uint8_t *args, size_t arg_len);
	void (*rpc_abort)(void *ctx);
	void (*rpc_query)(void *ctx, wg_cdnp_rpc_status_t *out);
	void (*read_drv_status)(void *ctx, uint16_t *reg0, uint16_t *reg1);
	void (*on_scope_cfg)(void *ctx, uint32_t ch_sel, uint16_t decimation);
	void (*read_inertia)(void *ctx, float *j_out, float *b_out);
	void (*write_inertia)(void *ctx, float j_val, float b_val);
	size_t (*read_nv_blob)(void *ctx, uint8_t *out, size_t max_len);
} wg_cdnp_hooks_t;

/* WG-CDNP v2 轻量扩展上下文（内嵌于 foc_protocol_t，零 malloc、不扩大原 regmap.mem） */
typedef struct {
	wg_cdnp_hooks_t hooks;
	uint32_t fast_loop_hz;	  /* 快环执行频率 (Hz，默认 20000) */
	uint32_t medium_loop_hz;  /* 中环执行频率 (Hz，默认 1000) */
	uint8_t elec_sensor_type; /* 当前电角度源 (0=磁编, 1=线性霍尔) */
	uint8_t axis_count;	  /* 本板电机轴数（默认 1） */
	uint16_t hw_rev;	  /* 硬件版本号（如 0x0431 表示 v4.3.1） */

	/* 仅镜像原结构体不直接存储的物理配置元参数 */
	float curr_bw_hz;	   /* 电流环极零点目标带宽 (Hz) */
	float notch_f0[2];	   /* 2 级机械谐振陷波中心频率 f0 (Hz) */
	float notch_q[2];	   /* 2 级机械谐振陷波品质因数 Q */
	float dt_ns;		   /* 死区补偿时间配置 (ns) */
	float inertia_j;	   /* 等效转动惯量 J (kg*m^2) */
	float damping_b;	   /* 等效粘滞阻尼 B (N*m*s/rad) */
	uint32_t scope_ch_sel;	   /* 动态 4 通道信号 ID（4 字节依次为 CH0..CH3） */
	uint16_t scope_decimation; /* 高速波形分频系数 */

	/* 快环中断耗时统计 (us) */
	volatile uint16_t isr_avg_us;
	volatile uint16_t isr_max_us;

	/* 端口 0x12 BLOB 分片写暂存区（校 CRC16 后原子提交，避免半写污染运行中查找表） */
	uint8_t blob_stage[WG_CDNP_BLOB_STAGE_SIZE];
	uint8_t blob_stage_id;
	uint16_t blob_stage_len;

	/* 端口 0x14 多轴预装同步触发槽位 */
	bool sync_armed;
	uint8_t sync_state;
	float sync_target;
	float sync_aux;
	uint16_t sync_last_seq;
} wg_cdnp_ctx_t;

/* 编译期合成当前固件的 32-bit 能力特征位图（忠实反映 foc_config.h 全部宏开关） */
uint32_t wg_cdnp_build_feature_bits(void);

/* 初始化 WG-CDNP v2 扩展上下文默认值 */
void wg_cdnp_init(wg_cdnp_ctx_t *ctx);

/* 记录一次快环 ISR 实际执行耗时 (us)，自动维护平滑均值与历史峰值 */
void wg_cdnp_record_isr_us(wg_cdnp_ctx_t *ctx, uint16_t elapsed_us);

/* 端口 0x05 扩展 SI 寄存器读取（offset >= 0x0500，支持单寄存器与连续多寄存器批量读） */
uint8_t wg_cdnp_reg_read(const kpcd_regmap_t *rm, const wg_cdnp_ctx_t *ctx, uint16_t offset,
			 bool is_default, uint8_t *out, size_t len);

/* 端口 0x05 扩展 SI 寄存器写入（offset >= 0x0500，临界区原子生效至控制器子模块） */
uint8_t wg_cdnp_reg_write(kpcd_regmap_t *rm, wg_cdnp_ctx_t *ctx, uint16_t offset,
			  const uint8_t *data, size_t len);

/* 端口 0x10 构造 32 字节结构化设备能力自发现载荷 */
size_t wg_cdnp_encode_capability(const wg_cdnp_ctx_t *ctx, uint8_t *out, size_t max_len);

/* 端口 0x13 构造 32 字节完整故障、DRV8323RS 与 ISR 负载诊断载荷 */
size_t wg_cdnp_encode_diag(const kpcd_regmap_t *rm, const wg_cdnp_ctx_t *ctx, uint8_t *out,
			   size_t max_len);

/* 端口 0x11 处理异步校准/辨识/系统任务 RPC 请求，返回应答载荷字节数（0 表示无回复） */
size_t wg_cdnp_handle_rpc(kpcd_regmap_t *rm, wg_cdnp_ctx_t *ctx, const uint8_t *payload,
			  size_t payload_len, uint8_t *resp, size_t resp_cap);

/* 端口 0x12 处理分片大块二进制对象（黑匣子/齿槽表/INL表/掉电参数）读写与提交请求 */
size_t wg_cdnp_handle_blob(kpcd_regmap_t *rm, wg_cdnp_ctx_t *ctx, const uint8_t *payload,
			   size_t payload_len, uint8_t *resp, size_t resp_cap);

/* 端口 0x14 处理多轴目标预装与广播/单播同步触发请求 */
size_t wg_cdnp_handle_sync(kpcd_regmap_t *rm, wg_cdnp_ctx_t *ctx, bool is_broadcast,
			   const uint8_t *payload, size_t payload_len, uint8_t *resp,
			   size_t resp_cap);

/* 按通道信号 ID 提取快环遥测样本值（供动态可配波形示波器快环采集调用，零浮点开销） */
foc_real_t wg_cdnp_sample_signal(const foc_motor_t *m, uint8_t sig_id);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_WG_CDNP_H */
