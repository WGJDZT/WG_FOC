#!/usr/bin/env python3
"""从单一真相源 comm/wg_cdnp_schema.json 自动生成固件 C 头文件与上位机 Python 协议定义。

用法：
    python3 scripts/gen_wg_cdnp.py
    python3 scripts/gen_wg_cdnp.py --studio-out ../WG_FOC_Studio/wg_foc_studio/protocol/wg_cdnp_defs.py
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SCHEMA = ROOT / "comm" / "wg_cdnp_schema.json"
DEFAULT_C_OUT = ROOT / "comm" / "wg_cdnp_defs.h"
DEFAULT_PY_OUT = ROOT.parent / "WG_FOC_Studio" / "wg_foc_studio" / "protocol" / "wg_cdnp_defs.py"


def _compute_schema_hash(schema: dict) -> int:
    canonical = json.dumps(schema, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    digest = hashlib.sha256(canonical).digest()
    return int.from_bytes(digest[:4], "big")


def _parse_int(val: int | str) -> int:
    return int(val, 0) if isinstance(val, str) else int(val)


def generate_c_header(schema: dict, schema_hash: int) -> str:
    ver_u16 = _parse_int(schema["protocol_version_u16"])
    lines: list[str] = [
        "/*",
        " * wg_cdnp_defs.h - WG-CDNP v2 协议常量、能力位掩码与扩展 SI 寄存器地址表",
        " *",
        " * 注意：本文件由 scripts/gen_wg_cdnp.py 从 comm/wg_cdnp_schema.json 自动生成，",
        " *       请修改 JSON Schema 后重新生成以保证固件与上位机零协议漂移。",
        " */",
        "",
        "#ifndef WG_FOC_WG_CDNP_DEFS_H",
        "#define WG_FOC_WG_CDNP_DEFS_H",
        "",
        "#include <stdint.h>",
        "",
        "#ifdef __cplusplus",
        'extern "C" {',
        "#endif",
        "",
        f"#define WG_CDNP_PROTO_VER (0x{ver_u16:04X}U)",
        f"#define WG_CDNP_SCHEMA_HASH (0x{schema_hash:08X}UL)",
        "#define WG_CDNP_EXT_REG_BASE (0x0500U)",
        "#define WG_CDNP_EXT_REG_END (0x0740U)",
        "",
        "/* ==================== WG-CDNP v2 扩展功能端口 (0x10..0x14) ==================== */",
    ]
    for p in schema["ports"]:
        pid = _parse_int(p["id"])
        lines.append(f"/* {p['desc']} */")
        lines.append(f"#define WG_CDNP_PORT_{p['name']} (0x{pid:02X}U)")

    if "hw_revs" in schema:
        lines.append("")
        lines.append("/* ==================== 硬件板型版本号 (CAPABILITY.hw_rev) ==================== */")
        for hw in schema["hw_revs"]:
            hid = _parse_int(hw["id"])
            lines.append(f"/* {hw['desc']} */")
            lines.append(f"#define WG_HW_REV_{hw['name']} (0x{hid:04X}U)")

    if "sensor_types" in schema:
        lines.append("")
        lines.append("/* ==================== 有感电角度传感器标准类型 ID (elec_sensor_type) ==================== */")
        for st in schema["sensor_types"]:
            lines.append(f"/* {st['desc']} */")
            lines.append(f"#define WG_SENSOR_TYPE_{st['name']} ({st['id']}U)")

    lines.append("")
    lines.append("/* ==================== 端口 0x10 能力自发现特征位图 (uint32_t) ==================== */")
    for cb in schema["capability_bits"]:
        lines.append(f"/* {cb['desc']} */")
        lines.append(f"#define WG_CAP_{cb['name']} (1UL << {cb['bit']}U)")

    lines.append("")
    lines.append("/* ==================== 端口 0x11 异步校准/任务 RPC 子命令与任务 ID ==================== */")
    for cmd in schema["rpc_commands"]:
        cid = _parse_int(cmd["id"])
        lines.append(f"/* {cmd['desc']} */")
        lines.append(f"#define WG_RPC_CMD_{cmd['name']} (0x{cid:02X}U)")
    lines.append("")
    for t in schema["rpc_tasks"]:
        lines.append(f"/* {t['desc']} */")
        lines.append(f"#define WG_RPC_TASK_{t['name']} ({t['id']}U)")

    lines.append("")
    lines.append("/* ==================== 端口 0x12 分片大对象 BLOB 子命令与对象 ID ==================== */")
    lines.append("#define WG_BLOB_CMD_INFO (0x00U)   /* 查询对象总字节数与 CRC16 */")
    lines.append("#define WG_BLOB_CMD_READ (0x01U)   /* 分片读取对象数据 */")
    lines.append("#define WG_BLOB_CMD_WRITE (0x02U)  /* 分片写入对象数据 */")
    lines.append("#define WG_BLOB_CMD_COMMIT (0x03U) /* 校验整块 CRC16 并原子激活生效 */")
    lines.append("")
    for b in schema["blob_ids"]:
        lines.append(f"/* {b['desc']} */")
        lines.append(f"#define WG_BLOB_ID_{b['name']} ({b['id']}U)")

    lines.append("")
    lines.append("/* ==================== 端口 0x14 多轴同步与原子事务子命令 ==================== */")
    lines.append("#define WG_SYNC_CMD_ARM_TARGET (0x01U) /* 预装目标模式与 SI 目标物理量 */")
    lines.append("#define WG_SYNC_CMD_EXEC_SYNC (0x02U)  /* 广播/单播同步生效全部已预装目标 */")
    lines.append("#define WG_SYNC_CMD_DISARM (0x03U)     /* 取消当前预装槽位 */")

    lines.append("")
    lines.append("/* ==================== 动态高速波形信号通道 ID (0..15) ==================== */")
    for s in schema["scope_signals"]:
        lines.append(f"/* {s['desc']} */")
        lines.append(f"#define WG_SCOPE_SIG_{s['name']} ({s['id']}U)")

    lines.append("")
    lines.append("/* ==================== 扩展零 RAM 稀疏 SI 寄存器地址 (0x0500..0x073F) ==================== */")
    for r in schema["ext_registers"]:
        off = _parse_int(r["offset"])
        macro = r["name"].upper()
        lines.append(f"/* {r['dtype']}: {r['desc']} */")
        lines.append(f"#define WG_REG_{macro[3:] if macro.startswith('WG_') else macro} (0x{off:04X}U)")

    lines.extend(
        [
            "",
            "#ifdef __cplusplus",
            "}",
            "#endif",
            "",
            "#endif /* WG_FOC_WG_CDNP_DEFS_H */",
            "",
        ]
    )
    return "\n".join(lines)


def generate_py_defs(schema: dict, schema_hash: int) -> str:
    ver_u16 = _parse_int(schema["protocol_version_u16"])
    lines: list[str] = [
        '"""WG-CDNP v2 协议常量、能力位掩码与扩展 SI 寄存器定义（由 WG_FOC/comm/wg_cdnp_schema.json 自动生成）。"""',
        "",
        "from __future__ import annotations",
        "",
        f"WG_CDNP_PROTO_VER = 0x{ver_u16:04X}",
        f"WG_CDNP_SCHEMA_HASH = 0x{schema_hash:08X}",
        "WG_CDNP_EXT_REG_BASE = 0x0500",
        "WG_CDNP_EXT_REG_END = 0x0740",
        "",
        "# ==================== 扩展功能端口 (0x10..0x14) ====================",
    ]
    for p in schema["ports"]:
        pid = _parse_int(p["id"])
        lines.append(f"WG_CDNP_PORT_{p['name']} = 0x{pid:02X}  # {p['desc']}")

    lines.append("")
    lines.append("WG_CDNP_PORT_NAMES: dict[int, str] = {")
    for p in schema["ports"]:
        pid = _parse_int(p["id"])
        lines.append(f'    0x{pid:02X}: "{p["name"]}(0x{pid:02X})",')
    lines.append("}")

    if "hw_revs" in schema:
        lines.append("")
        lines.append("# ==================== 硬件板型版本号 ====================")
        for hw in schema["hw_revs"]:
            hid = _parse_int(hw["id"])
            lines.append(f"WG_HW_REV_{hw['name']} = 0x{hid:04X}  # {hw['desc']}")
        lines.append("WG_HW_REV_NAMES: dict[int, str] = {")
        for hw in schema["hw_revs"]:
            hid = _parse_int(hw["id"])
            lines.append(f'    0x{hid:04X}: "{hw["desc"]}",')
        lines.append("}")

    if "sensor_types" in schema:
        lines.append("")
        lines.append("# ==================== 有感电角度传感器标准类型 ID ====================")
        for st in schema["sensor_types"]:
            lines.append(f"WG_SENSOR_TYPE_{st['name']} = {st['id']}  # {st['desc']}")
        lines.append("WG_SENSOR_TYPE_DESCS: dict[int, str] = {")
        for st in schema["sensor_types"]:
            lines.append(f'    {st["id"]}: "{st["desc"]}",')
        lines.append("}")

    lines.append("")
    lines.append("# ==================== 端口 0x10 能力自发现特征位图 ====================")
    for cb in schema["capability_bits"]:
        lines.append(f"WG_CAP_{cb['name']} = 1 << {cb['bit']}  # {cb['desc']}")

    lines.append("")
    lines.append("WG_CAP_LABELS: tuple[tuple[int, str, str], ...] = (")
    for cb in schema["capability_bits"]:
        lines.append(f'    (1 << {cb["bit"]}, "{cb["name"]}", "{cb["desc"]}"),')
    lines.append(")")

    lines.append("")
    lines.append("# ==================== 端口 0x11 异步任务 RPC ====================")
    for cmd in schema["rpc_commands"]:
        cid = _parse_int(cmd["id"])
        lines.append(f"WG_RPC_CMD_{cmd['name']} = 0x{cid:02X}")
    for t in schema["rpc_tasks"]:
        lines.append(f"WG_RPC_TASK_{t['name']} = {t['id']}")
    lines.append("WG_RPC_TASK_NAMES: dict[int, str] = {")
    for t in schema["rpc_tasks"]:
        lines.append(f'    {t["id"]}: "{t["desc"]}",')
    lines.append("}")

    lines.append("")
    lines.append("# ==================== 端口 0x12 分片 BLOB ====================")
    lines.append("WG_BLOB_CMD_INFO = 0x00")
    lines.append("WG_BLOB_CMD_READ = 0x01")
    lines.append("WG_BLOB_CMD_WRITE = 0x02")
    lines.append("WG_BLOB_CMD_COMMIT = 0x03")
    for b in schema["blob_ids"]:
        lines.append(f"WG_BLOB_ID_{b['name']} = {b['id']}")
    lines.append("WG_BLOB_NAMES: dict[int, str] = {")
    for b in schema["blob_ids"]:
        lines.append(f'    {b["id"]}: "{b["desc"]}",')
    lines.append("}")

    lines.append("")
    lines.append("# ==================== 端口 0x14 多轴同步触发 ====================")
    lines.append("WG_SYNC_CMD_ARM_TARGET = 0x01")
    lines.append("WG_SYNC_CMD_EXEC_SYNC = 0x02")
    lines.append("WG_SYNC_CMD_DISARM = 0x03")

    lines.append("")
    lines.append("# ==================== 动态波形通道信号 ID ====================")
    for s in schema["scope_signals"]:
        lines.append(f"WG_SCOPE_SIG_{s['name']} = {s['id']}")
    lines.append("WG_SCOPE_SIGNALS: tuple[tuple[int, str, str], ...] = (")
    for s in schema["scope_signals"]:
        lines.append(f'    ({s["id"]}, "{s["name"]}", "{s["desc"]}"),')
    lines.append(")")

    lines.append("")
    lines.append("# ==================== 扩展 SI 寄存器定义 (0x0500..0x073F) ====================")
    lines.append("# (offset, name, dtype, group, default, readonly, unit, desc)")
    lines.append("WG_CDNP_EXT_REG_SPECS: tuple[tuple[int, str, str, str, int | float, bool, str, str], ...] = (")
    for r in schema["ext_registers"]:
        off = _parse_int(r["offset"])
        ro = "True" if r["readonly"] else "False"
        lines.append(
            f'    (0x{off:04X}, "{r["name"]}", "{r["dtype"]}", "{r["group"]}", '
            f'{r["default"]!r}, {ro}, "{r["unit"]}", "{r["desc"]}"),'
        )
    lines.append(")")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate WG-CDNP v2 C & Python protocol definitions")
    parser.add_argument("--schema", type=Path, default=DEFAULT_SCHEMA)
    parser.add_argument("--c-out", type=Path, default=DEFAULT_C_OUT)
    parser.add_argument("--studio-out", type=Path, default=DEFAULT_PY_OUT)
    args = parser.parse_args()

    schema = json.loads(args.schema.read_text(encoding="utf-8"))
    schema_hash = _compute_schema_hash(schema)

    args.c_out.write_text(generate_c_header(schema, schema_hash), encoding="utf-8")
    print(f"Generated C header : {args.c_out} (hash=0x{schema_hash:08X})")

    if args.studio_out.parent.is_dir():
        args.studio_out.write_text(generate_py_defs(schema, schema_hash), encoding="utf-8")
        print(f"Generated Py module: {args.studio_out} (hash=0x{schema_hash:08X})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
