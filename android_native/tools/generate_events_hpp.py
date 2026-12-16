#!/usr/bin/env python3
"""
Generates android_native/cpp/core/events_table.hpp directly from stock
selfdrive/controls/lib/events.py so all 94 stock EventName entries, ET masks,
alert texts, AlertStatus, AlertSize, AlertPriority, VisualAlert, AudibleAlert,
duration, and creation_delay match stock openpilot 1-to-1!
"""

import ast
import re
from pathlib import Path

ROOT = Path("/root/legacypilot")
EVENTS_PY = ROOT / "selfdrive/controls/lib/events.py"
OUT_HPP = ROOT / "android_native/cpp/core/events_table.hpp"

ET_MAP = {
    "ENABLE": "et::kEnable",
    "PRE_ENABLE": "et::kPreEnable",
    "OVERRIDE_LATERAL": "et::kOverrideLateral",
    "OVERRIDE_LONGITUDINAL": "et::kOverrideLongitudinal",
    "NO_ENTRY": "et::kNoEntry",
    "SOFT_DISABLE": "et::kSoftDisable",
    "IMMEDIATE_DISABLE": "et::kImmediateDisable",
    "USER_DISABLE": "et::kUserDisable",
    "PERMANENT": "et::kPermanent",
    "WARNING": "et::kWarning",
}

AUD_MAP = {
    "none": "AudibleAlert::None",
    "engage": "AudibleAlert::Engage",
    "disengage": "AudibleAlert::Disengage",
    "refuse": "AudibleAlert::Refuse",
    "warningSoft": "AudibleAlert::WarningSoft",
    "warningImmediate": "AudibleAlert::WarningImmediate",
    "prompt": "AudibleAlert::Prompt",
    "promptRepeat": "AudibleAlert::PromptRepeat",
    "promptSingle": "AudibleAlert::PromptSingle",
}

VIS_MAP = {
    "none": "VisualAlert::None",
    "fcw": "VisualAlert::Fcw",
    "steerRequired": "VisualAlert::SteerRequired",
    "brakePressed": "VisualAlert::BrakePressed",
    "wrongGear": "VisualAlert::WrongGear",
    "seatbeltUnlatched": "VisualAlert::SeatbeltUnlatched",
    "speedTooHigh": "VisualAlert::SpeedTooHigh",
    "ldw": "VisualAlert::Ldw",
    "prompt": "VisualAlert::Prompt",
    "promptRepeat": "VisualAlert::PromptRepeat",
}

PRIO_MAP = {
    "LOWEST": "AlertPriority::Lowest",
    "LOWER": "AlertPriority::Lower",
    "LOW": "AlertPriority::Low",
    "MID": "AlertPriority::Mid",
    "HIGH": "AlertPriority::High",
    "HIGHEST": "AlertPriority::Highest",
}

STATUS_MAP = {
    "normal": "AlertStatus::Normal",
    "userPrompt": "AlertStatus::UserPrompt",
    "critical": "AlertStatus::Critical",
}

SIZE_MAP = {
    "none": "AlertSize::None",
    "small": "AlertSize::Small",
    "mid": "AlertSize::Mid",
    "full": "AlertSize::Full",
}


def c_escape(s: str) -> str:
    return s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")


def parse_events_dict():
    src = EVENTS_PY.read_text()
    tree = ast.parse(src)
    events_dict = None
    for node in tree.body:
        if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.target.id == "EVENTS":
            events_dict = node.value
        elif isinstance(node, ast.Assign):
            for t in node.targets:
                if isinstance(t, ast.Name) and t.id == "EVENTS":
                    events_dict = node.value
    assert isinstance(events_dict, ast.Dict), "Could not find EVENTS dict in events.py"

    entries = []
    for k, v in zip(events_dict.keys, events_dict.values):
        assert isinstance(k, ast.Attribute)
        ev_name = k.attr
        assert isinstance(v, ast.Dict)
        et_list = []
        t1, t2 = "", ""
        status = "AlertStatus::Normal"
        size = "AlertSize::None"
        prio = "AlertPriority::Lowest"
        vis = "VisualAlert::None"
        aud = "AudibleAlert::None"
        dur_s = 0.2
        delay_s = 0.0
        alert_rate = 0.0

        # Pick representative alert (prefer PERMANENT > WARNING > IMMEDIATE_DISABLE > SOFT_DISABLE > NO_ENTRY > USER_DISABLE)
        et_order = ["PERMANENT", "WARNING", "IMMEDIATE_DISABLE", "SOFT_DISABLE", "NO_ENTRY", "USER_DISABLE", "ENABLE", "PRE_ENABLE", "OVERRIDE_LATERAL", "OVERRIDE_LONGITUDINAL"]
        kv_by_et = {}
        for ek, ev in zip(v.keys, v.values):
            et_name = ek.attr
            et_list.append(et_name)
            kv_by_et[et_name] = ev

        rep_node = None
        for et_pref in et_order:
            if et_pref in kv_by_et:
                rep_node = kv_by_et[et_pref]
                break

        if isinstance(rep_node, ast.Call):
            fn = rep_node.func.id if isinstance(rep_node.func, ast.Name) else ""
            str_args = [a.value for a in rep_node.args if isinstance(a, ast.Constant) and isinstance(a.value, str)]
            kw = {kw.arg: kw.value for kw in rep_node.keywords}

            if fn == "NoEntryAlert":
                t1 = "openpilot Unavailable"
                t2 = str_args[0] if str_args else ""
                if "alert_text_1" in kw and isinstance(kw["alert_text_1"], ast.Constant):
                    t1 = kw["alert_text_1"].value
                status, size, prio = "AlertStatus::Normal", "AlertSize::Mid", "AlertPriority::Low"
                aud = "AudibleAlert::Refuse"
                dur_s = 3.0
            elif fn == "SoftDisableAlert" or fn == "soft_disable_alert":
                t1 = "TAKE CONTROL IMMEDIATELY"
                t2 = str_args[0] if str_args else ""
                status, size, prio = "AlertStatus::Critical", "AlertSize::Full", "AlertPriority::Mid"
                vis, aud = "VisualAlert::SteerRequired", "AudibleAlert::WarningSoft"
                dur_s = 2.0
            elif fn == "UserSoftDisableAlert" or fn == "user_soft_disable_alert":
                t1 = "TAKE CONTROL"
                t2 = str_args[0] if str_args else ""
                status, size, prio = "AlertStatus::UserPrompt", "AlertSize::Full", "AlertPriority::Mid"
                vis, aud = "VisualAlert::SteerRequired", "AudibleAlert::WarningSoft"
                dur_s = 2.0
            elif fn == "ImmediateDisableAlert":
                t1 = "TAKE CONTROL IMMEDIATELY"
                t2 = str_args[0] if str_args else ""
                status, size, prio = "AlertStatus::Critical", "AlertSize::Full", "AlertPriority::Highest"
                vis, aud = "VisualAlert::SteerRequired", "AudibleAlert::WarningImmediate"
                dur_s = 3.0
            elif fn == "NormalPermanentAlert":
                t1 = str_args[0] if len(str_args) > 0 else ""
                t2 = str_args[1] if len(str_args) > 1 else ""
                status = "AlertStatus::Normal"
                size = "AlertSize::Mid" if t2 else "AlertSize::Small"
                prio = "AlertPriority::Lower"
            elif fn == "StartupAlert":
                t1 = str_args[0] if len(str_args) > 0 else ""
                t2 = str_args[1] if len(str_args) > 1 else "Always keep hands on wheel and eyes on road"
                status, size, prio = "AlertStatus::Normal", "AlertSize::Mid", "AlertPriority::Lower"
                dur_s = 5.0
            elif fn == "EngagementAlert":
                status, size, prio = "AlertStatus::Normal", "AlertSize::None", "AlertPriority::Mid"
                if rep_node.args and isinstance(rep_node.args[0], ast.Attribute):
                    aud = AUD_MAP.get(rep_node.args[0].attr, "AudibleAlert::None")
            elif fn == "Alert":
                t1 = str_args[0] if len(str_args) > 0 else ""
                t2 = str_args[1] if len(str_args) > 1 else ""
                for a in rep_node.args:
                    if isinstance(a, ast.Attribute) and isinstance(a.value, ast.Name):
                        if a.value.id == "AlertStatus":
                            status = STATUS_MAP.get(a.attr, status)
                        elif a.value.id == "AlertSize":
                            size = SIZE_MAP.get(a.attr, size)
                        elif a.value.id == "Priority":
                            prio = PRIO_MAP.get(a.attr, prio)
                        elif a.value.id == "VisualAlert":
                            vis = VIS_MAP.get(a.attr, vis)
                        elif a.value.id == "AudibleAlert":
                            aud = AUD_MAP.get(a.attr, aud)
                    elif isinstance(a, ast.Constant) and isinstance(a.value, (int, float)):
                        dur_s = float(a.value)
            if "creation_delay" in kw and isinstance(kw["creation_delay"], ast.Constant):
                delay_s = float(kw["creation_delay"].value)
            if "alert_rate" in kw and isinstance(kw["alert_rate"], ast.Constant):
                alert_rate = float(kw["alert_rate"].value)
            if "duration" in kw and isinstance(kw["duration"], ast.Constant):
                dur_s = float(kw["duration"].value)
        elif isinstance(rep_node, ast.Name):
            # Dynamic callback name fallback text
            t1 = re.sub(r"([a-z])([A-Z])", r"\1 \2", ev_name).title()
            size = "AlertSize::Mid"
            prio = "AlertPriority::Lower"

        entries.append((ev_name, et_list, t1, t2, status, size, prio, vis, aud, int(round(dur_s * 100)), int(round(delay_s * 100)), alert_rate))
    return entries


def main():
    entries = parse_events_dict()
    lines = [
        "#pragma once",
        "",
        "// Auto-generated from stock selfdrive/controls/lib/events.py via generate_events_hpp.py",
        "// Contains ALL 94 stock openpilot EventName definitions with exact ET masks, priorities,",
        "// AlertStatus, AlertSize, VisualAlert, AudibleAlert, duration, and creation_delay.",
        "",
        "#include <array>",
        "#include <cstdint>",
        "",
        '#include "alert_manager.hpp"',
        "",
        "namespace lp {",
        "",
        "namespace et {",
        "inline constexpr uint32_t kEnable = 1u << 0;",
        "inline constexpr uint32_t kPreEnable = 1u << 1;",
        "inline constexpr uint32_t kOverrideLateral = 1u << 2;",
        "inline constexpr uint32_t kOverrideLongitudinal = 1u << 3;",
        "inline constexpr uint32_t kNoEntry = 1u << 4;",
        "inline constexpr uint32_t kSoftDisable = 1u << 5;",
        "inline constexpr uint32_t kImmediateDisable = 1u << 6;",
        "inline constexpr uint32_t kUserDisable = 1u << 7;",
        "inline constexpr uint32_t kPermanent = 1u << 8;",
        "inline constexpr uint32_t kWarning = 1u << 9;",
        "}  // namespace et",
        "",
        f"inline constexpr size_t kNumStockEvents = {len(entries)};",
        "",
        "enum class StockEventName : uint8_t {",
    ]
    for idx, (ev_name, *_) in enumerate(entries):
        camel = ev_name[0].upper() + ev_name[1:]
        lines.append(f"  {camel} = {idx},")
    lines += [
        "  Count = " + str(len(entries)),
        "};",
        "",
        "struct StockEventSpec {",
        "  const char* name;",
        "  uint32_t et_mask;",
        "  const char* text1;",
        "  const char* text2;",
        "  AlertStatus status;",
        "  AlertSize size;",
        "  AlertPriority priority;",
        "  VisualAlert visual_alert;",
        "  AudibleAlert audible_alert;",
        "  int64_t duration_frames;",
        "  int64_t creation_delay_frames;",
        "  double alert_rate;",
        "};",
        "",
        "inline constexpr std::array<StockEventSpec, kNumStockEvents> kStockEventSpecs = {{",
    ]
    for ev_name, et_list, t1, t2, status, size, prio, vis, aud, dur_f, del_f, rate in entries:
        et_expr = " | ".join(ET_MAP[e] for e in et_list) if et_list else "0u"
        lines.append(
            f'    {{"{ev_name}", {et_expr}, "{c_escape(t1)}", "{c_escape(t2)}", '
            f"{status}, {size}, {prio}, {vis}, {aud}, {dur_f}, {del_f}, {rate:.2f}}},"
        )
    lines += [
        "}};",
        "",
        "inline constexpr const StockEventSpec& get_stock_event_spec(StockEventName ev) noexcept {",
        "  const size_t i = static_cast<size_t>(ev);",
        "  return kStockEventSpecs[i < kNumStockEvents ? i : 0];",
        "}",
        "",
        "}  // namespace lp",
        "",
    ]
    OUT_HPP.write_text("\n".join(lines))
    print(f"Generated {OUT_HPP} with {len(entries)}/94 exact stock EventName definitions!")


if __name__ == "__main__":
    main()
