#!/usr/bin/env python3
"""Generate the manager process matrix and source symbol dump with Universal Ctags."""

import argparse
import ast
import csv
import json
import re
import subprocess
import tokenize
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CONFIG = "selfdrive/manager/process_config.py"
PIPELINE = "android_native/cpp/android/pipeline.cpp"
CORE = "android_native/cpp/core/"
ANDROID = "android_native/cpp/android/"
ACTIVITY = "android_native/app/app/src/main/java/com/legacypilot/nativeapp/MainActivity.kt"
UPLOADER = ACTIVITY.replace("MainActivity.kt", "RouteUploader.kt")
TOMBSTONES = ACTIVITY.replace("MainActivity.kt", "TombstoneCollector.kt")
SOURCE_SUFFIXES = {".py", ".pyx", ".c", ".cc", ".cpp", ".h", ".hpp", ".cl", ".kt"}
EXCLUDED = {"test", "tests", "testdata", "translations"}

# Service-owned sources and selected shared dependencies. Paths and globs are repo-relative.
SOURCES = {
    "manager": ("selfdrive/manager/{manager,process,process_config,helpers}.py common/{params.cc,params.h}",
                CORE + "{process_manager,params_store,service_bus,ratekeeper}.hpp " + ANDROID + "{pipeline,jni_bridge}.*"),
    "camerad": ("selfdrive/camerad", ANDROID + "camera_ndk.* " + CORE + "{camera_math,intrinsic_calibrator}.hpp"),
    "clocksd": ("system/clocksd", CORE + "clocks_service.hpp"),
    "proclogd": ("system/proclogd", CORE + "system_services.hpp"),
    "modeld": ("selfdrive/legacy_modeld selfdrive/hybrid_modeld",
               CORE + "{driving_engine,model_output,thneed_runner,cl_loader,cl_preprocess}.*"),
    "sensord": ("system/sensord/{sensors,sensors_qcom.cc,sensors_qcom2.cc}", ANDROID + "sensor_ndk.*"),
    "ui": ("selfdrive/ui/{ui.cc,ui.h,qt}", ANDROID + "{stock_ui,gl_renderer,ui_canvas}.* " + ACTIVITY),
    "soundd": ("selfdrive/ui/soundd", ANDROID + "sound_ndk.*"),
    "locationd": ("selfdrive/locationd/{locationd.cc,locationd.h,liblocationd.cc,helpers.py} "
                  "selfdrive/locationd/models/{live_kf.*,constants.py}",
                  CORE + "location_service.hpp android_native/cpp/generated/rednose/live* " + ACTIVITY),
    "boardd": ("selfdrive/boardd panda/board/{can_definitions.h,safety.h,safety_declarations.h}",
               CORE + "{panda_service,safety_model}.hpp"),
    "calibrationd": ("selfdrive/locationd/calibrationd.py", CORE + "{live_calibration,intrinsic_calibrator}.hpp"),
    "torqued": ("selfdrive/locationd/torqued.py", CORE + "torque_service.hpp"),
    "controlsd": ("selfdrive/controls/controlsd.py selfdrive/controls/lib/{alertmanager,events,drive_helpers,"
                  "latcontrol*,longcontrol,pid,vehicle_model}.py",
                  CORE + "{controls_service,alert_manager,events_table,drive_helpers,latcontrol,longcontrol,"
                  "pid_controller,vehicle_model,safety_model}.hpp"),
    "deleter": ("selfdrive/loggerd/deleter.py", CORE + "system_services.hpp"),
    "dmonitoringd": ("selfdrive/legacy_monitoring/{dmonitoringd,driver_monitor}.py",
                     CORE + "{dmonitoring_service,service_bus}.hpp"),
    "dmonitoringmodeld": ("selfdrive/hybrid_modeld/{dmonitoringmodeld.cc,models/dmonitoring.*}",
                          ANDROID + "{driver_monitoring_model.*,camera_ndk.*} " +
                          CORE + "{dmonitoring_service,service_bus}.hpp"),
    "pandad": ("selfdrive/boardd/{pandad.py,set_time.py} panda/__init__.py",
               CORE + "panda_service.hpp " + ACTIVITY),
    "paramsd": ("selfdrive/locationd/{paramsd.py,models/car_kf.py}",
                CORE + "{params_service,params_store}.hpp android_native/cpp/generated/rednose/car*"),
    "ubloxd": ("system/ubloxd", CORE + "ublox_service.hpp"),
    "plannerd": ("selfdrive/controls/plannerd.py selfdrive/controls/lib/{lateral_planner,longitudinal_planner,"
                 "desire_helper}.py selfdrive/controls/lib/{lateral_mpc_lib,longitudinal_mpc_lib}/*mpc.py",
                 CORE + "{planner_service,acados_mpc}.hpp android_native/cpp/generated/{lat_mpc,long_mpc}"),
    "radard": ("selfdrive/controls/radard.py common/kalman/simple_kalman.py", CORE + "radar_service.hpp"),
    "thermald": ("selfdrive/thermald", CORE + "thermal_service.hpp"),
    "loggerd": ("selfdrive/loggerd/{main.cc,bootlog.cc,config.py,encoder.h,logger*,omx_encoder.*,raw_logger.*}",
                CORE + "{logger_service.cpp,logger_service.hpp,service_bus.hpp}"),
    "logcatd": ("system/logcatd", ANDROID + "logcat_service.*"),
    # Registered stock processes without a native Android service.
    "androidd": ("system/hardware/eon/androidd.py", ""),
    "bridge": ("cereal/messaging/bridge.cc", ""),
    "logmessaged": ("system/{logmessaged,swaglog}.py common/logging_extra.py",
                    CORE + "{logmessage_service.*,service_bus.hpp} " + ANDROID + "native_log_capture.*"),
    "manage_athenad": ("selfdrive/athena", ""),
    "rtshield": ("selfdrive/rtshield.py", ""),
    "shutdownd": ("system/hardware/eon/shutdownd.py", ""),
    "tombstoned": ("selfdrive/tombstoned.py", TOMBSTONES),
    "updated": ("selfdrive/updated.py", ""),
    "uploader": ("selfdrive/loggerd/{config,uploader,xattr_cache}.py", UPLOADER + " " + ACTIVITY),
    # Declarations retained as comments in the stock process configuration.
    "encoderd": ("system/loggerd/{encoderd.cc,encoder,video_writer.*,config.py}",
                 ANDROID + "road_encoder.* " + CORE + "{logger_service.*,service_bus.hpp}"),
    "stream_encoderd": ("system/loggerd/{encoderd.cc,encoder,video_writer.*,config.py}", ""),
    "laikad": ("selfdrive/locationd/laikad.py selfdrive/locationd/models/{gnss_helpers,gnss_kf,loc_kf}.py",
               CORE + "{location_service,ublox_service,service_bus}.hpp"),
    "mapsd": ("selfdrive/navd/{main.cc,map_renderer.*}", ""),
    "micd": ("system/micd.py", ""),
    "navd": ("selfdrive/navd/{navd,helpers,set_destination}.py", ""),
    "navmodeld": ("selfdrive/modeld/{navmodeld.cc,models/nav.*}", ""),
    "pigeond": ("system/sensord/pigeond.py selfdrive/boardd/pigeon.*", CORE + "{pigeon_service,panda_service}.hpp"),
    "rawgpsd": ("system/sensord/rawgps/{rawgpsd,modemdiag,structs}.py", ACTIVITY + " " + ANDROID + "jni_bridge.cpp"),
    "statsd": ("selfdrive/statsd.py", CORE + "stats_service.hpp"),
    "timezoned": ("system/timezoned.py", ""),
    "webjoystick": ("tools/bodyteleop/{web,bodyav}.py", ""),
    # Shared code and gaps outside the process registry.
    "common": ("common/{realtime,filter_simple,stat_live}.py common/transformations",
               CORE + "{camera_math,ratekeeper,thermal_service,json_min}.hpp"),
    "safety_model": ("panda/board/{can_definitions,safety,safety_declarations}.h", CORE + "safety_model.hpp"),
    "vehicle_can": ("selfdrive/car opendbc/can panda/board/safety",
                    CORE + "{controls_service,panda_service,safety_model,service_bus}.hpp"),
}

MERGED = {"boardd": "pandad"}
APP_MANAGED = {"uploader": (UPLOADER, "App-managed, off-road"),
               "tombstoned": (TOMBSTONES, "App-managed, on launch")}
NOTES = {
    "boardd": "Stock entry has enabled=False. Android board I/O runs inside pandad.",
    "deleter": "Route cleanup runs separately from process logging.",
    "modeld": "Stock chooses the hybrid or legacy model with dp_0813. Android uses its portable driving model.",
    "dmonitoringd": "Uses fresh camera-model results and falls back to passive monitoring when the stream is unavailable.",
    "dmonitoringmodeld": "Runs the pinned stock ONNX model on front-camera frames alongside the road camera.",
    "locationd": "Android supplies device GPS through LocationManager.",
    "pandad": "Android uses USB. Vehicle-specific CAN integration is open and the pipeline uses NoOutput.",
    "clocksd": "Android derives modem uptime from CLOCK_BOOTTIME.",
    "sensord": "Android uses NDK sensor APIs.",
    "androidd": "Legacy EON Android system integration.",
    "bridge": "Messaging bridge for non-car configurations and development.",
    "logcatd": "App-process Android logcat entries are recorded as androidLog events. Privileged buffers and other PIDs are outside the app capture scope.",
    "loggerd": "Partial port. Writes stock-schema rlog/qlog and aligned road video. Full topic coverage, and other camera streams remain open. The uploader compresses logs when sending.",
    "logmessaged": "Collects app-native diagnostics, rotates on-disk swaglog files, and publishes logMessage and errorLogMessage. Android uses liblog instead of the Python ZeroMQ transport.",
    "manage_athenad": "Athena supervisor and remote-service integration.",
    "rtshield": "Legacy EON real-time CPU shielding.",
    "shutdownd": "Legacy EON shutdown handling.",
    "tombstoned": "Recovers the app’s own native crash metadata and any available Android tombstone after restart.",
    "updated": "Stock updater.",
    "uploader": "Android uploads closed qlog and rlog files off-road to a configured Connect Killer server. Road video remains local.",
    "encoderd": "Android uses MediaCodec for HEVC road video and route encode indices. Stock legacy loggerd runs road encoding internally.",
    "stream_encoderd": "Streaming mode of the dedicated video encoder.",
    "laikad": "Android has UBX parsing and the GNSS input consumer. The positioning producer is missing.",
    "mapsd": "Navigation map renderer.",
    "micd": "Cabin microphone sound-level monitoring.",
    "navd": "Turn-by-turn navigation routing and instructions.",
    "navmodeld": "Navigation-model inference.",
    "pigeond": "Managed receiver worker for Grey Panda UART GPS. It supplies raw UBX to ubloxd.",
    "rawgpsd": "Android uses LocationManager for position fixes. Qualcomm raw GNSS access is absent.",
    "statsd": "Aggregates Android device and service metrics and writes local line-protocol files.",
    "timezoned": "GPS-based timezone updates.",
    "webjoystick": "The named module is absent in this checkout. The TSV indexes the related body-teleop tools.",
}
EON_ONLY = {"androidd", "rtshield", "shutdownd"}
ALTERNATIVES = {"rawgpsd"}


def source_files(patterns):
    files = set()
    for pattern in patterns.split():
        match = re.search(r"{([^{}]+)}", pattern)
        expanded = [pattern] if match is None else [
            pattern[:match.start()] + part + pattern[match.end():] for part in match[1].split(",")
        ]
        for item in expanded:
            paths = list(ROOT.glob(item))
            if not paths:
                raise ValueError(f"Source selection matched no paths: {item}")
            for path in paths:
                for candidate in path.rglob("*") if path.is_dir() else [path]:
                    relative = candidate.relative_to(ROOT)
                    if (candidate.is_file() and relative.suffix in SOURCE_SUFFIXES
                            and not EXCLUDED.intersection(relative.parts)):
                        files.add(relative.as_posix())
    return sorted(files)


def stock_processes(src):
    tree = ast.parse(src)
    registered = next(node.value for node in tree.body if isinstance(node, ast.Assign)
                      and any(isinstance(target, ast.Name) and target.id == "procs" for target in node.targets))
    for call in registered.elts:
        kind = call.func.id
        callback_index = {"NativeProcess": 3, "PythonProcess": 2}.get(kind)
        callback = ast.unparse(call.args[callback_index]) if callback_index is not None else "always_run"
        enabled = next((ast.unparse(kw.value) for kw in call.keywords if kw.arg == "enabled"), "True")
        yield call.args[0].value, kind, ast.unparse(call.args[1]), callback, enabled, call.lineno


def commented_processes():
    with (ROOT / CONFIG).open(encoding="utf-8") as stream:
        comments = tokenize.generate_tokens(stream.readline)
        for token in comments:
            if token.type != tokenize.COMMENT:
                continue
            match = re.match(r'#\s*(?:Native|Python|Daemon)Process\("([^"]+)"', token.string)
            if match:
                yield match[1], token.start[0]


def android_registrations():
    pattern = re.compile(r'register_thread\("([^"]+)",\s*ThreadPolicy::(\w+)')
    return {
        match[1]: (match[2], line_number)
        for line_number, line in enumerate((ROOT / PIPELINE).read_text().splitlines(), 1)
        for match in pattern.finditer(line)
    }


def link(path, line=None, label=None):
    anchor = f"#L{line}" if line else ""
    return f"[{label or Path(path).name}](../{path}{anchor})"


def source_status(name, sections):
    if name in EON_ONLY:
        return "EON-only gap"
    if name in ALTERNATIVES:
        return "Android alternative"
    return "Partial helpers" if sections[name]["android"] else "Missing"


def write_matrix(path, stock, commented, android, sections, counts):
    registered = {row[0] for row in stock}
    direct = len(registered & android.keys())
    merged = len(registered & MERGED.keys())
    missing = sorted(registered - android.keys() - MERGED.keys() - APP_MANAGED.keys())
    with path.open("w", encoding="utf-8") as out:
        def write(value=""):
            print(value, file=out)

        write("# Manager service inventory")
        write()
        write(f"[manager.py](../selfdrive/manager/manager.py) calls "
              f"[ensure_running](../selfdrive/manager/process.py) with the registry from "
              f"[process_config.py](../{CONFIG}). A process starts when its enabled expression and callback "
              "both pass and its name is absent from the manager's ignore list.")
        write()
        write(f"- **{len(stock)} stock registry entries**, including the disabled `boardd` entry. "
              f"**{direct}** have direct Android registrations. "
              f"Android runs **{merged}** inside another service thread and **{len(registered & APP_MANAGED.keys())}** via the app lifecycle.")
        write(f"- **{len(missing)} stock entries** have no Android service. "
              f"An additional **{len(commented)} declarations** are commented out in this checkout.")
        extra_threads = sorted(android.keys() - registered)
        if extra_threads:
            names = ", ".join(f"`{name}`" for name in extra_threads)
            write(f"- Android supervises **{len(android)} threads** in total, including {names} outside the stock process registry.")
        write("- Stock ignores Athena and upload on unregistered devices, Panda with `NOBOARD`, "
              "logging processes with `dp_logging` disabled, and u-blox with `dp_no_gps_ctrl` enabled. "
              "`BLOCK` adds an explicit process deny list. `PREPAREONLY` skips the run loop.")
        write("- The supervisor is outside the managed-process registry. Android uses "
              f"{link(CORE + 'process_manager.hpp')} and {link(PIPELINE)}.")
        write()
        write("## Remaining registered services")
        write()
        write("| Service | Android status | Capability |")
        write("| --- | --- | --- |")
        for name in missing:
            write(f"| [`{name}`](#{name}) | {source_status(name, sections)} | {NOTES.get(name, '')} |")
        write()
        write("Vehicle fingerprinting, the DBC parser/packer integration, vehicle-specific CAN "
              "state and controls, and OEM Panda safety hooks are tracked under "
              "[vehicle_can](#vehicle_can). Android currently uses `NoOutput`.")
        write()
        write("## Runtime policies")
        write()
        write("Stock reads the started state from `deviceState` and publishes `managerState`. "
              "`driverview` runs when started or when `IsDriverViewEnabled` is set. "
              "`logging` runs on-road unless a non-car configuration disables logging. "
              "`ublox` requires on-road state and u-blox availability. "
              "`notcar` runs on-road with `CarParams.notCar` set.")
        write()
        write("Android starts off-road. Its supervisor follows `device_state.started`, which requires "
              "fresh Panda ignition and a thermal status below `Danger`. The camera preview and "
              "calibration screens request driver-view scheduling independently.")
        write()
        write("Android reads `NOBOARD`, `BLOCK`, `dp_logging`, `dp_no_gps_ctrl`, and "
              "`IsDriverViewEnabled` from the app's `files/params` directory. `NOBOARD` and "
              "`BLOCK` may also come from the environment. The supervisor publishes `IsOnroad`, "
              "`IsOffroad`, and `UbloxAvailable` in the same directory.")
        write()
        write("The watchdog detects missed startup and operating heartbeats and requests a cooperative stop. "
              "A stuck worker stays unhealthy while the supervisor continues monitoring other services. "
              "The worker can restart after it exits. A permanently stuck worker forces app-process "
              "termination if pipeline shutdown reaches its five-second deadline.")
        write()
        write("| Stock entry | Type | Stock target | Stock callback | Enabled | Android scheduling | Notes |")
        write("| --- | --- | --- | --- | --- | --- | --- |")
        for name, kind, target, callback, enabled, line in stock:
            if name in android:
                policy, native_line = android[name]
                native = link(PIPELINE, native_line, policy)
            elif name in MERGED:
                host = MERGED[name]
                policy, native_line = android[host]
                native = f"Merged into {link(PIPELINE, native_line, host)} (`{policy}`)"
            elif name in APP_MANAGED:
                path, schedule = APP_MANAGED[name]
                native = link(path, label=schedule)
            else:
                native = source_status(name, sections)
            write(f"| {link(CONFIG, line, name)} | {kind} | `{target}` | `{callback}` | `{enabled}` | "
                  f"{native} | {NOTES.get(name, '')} |")
        write()
        write("## Commented-out stock declarations")
        write()
        write("| Declaration | Android status | Capability |")
        write("| --- | --- | --- |")
        for name, line in commented:
            status = source_status(name, sections)
            if name in android:
                policy, native_line = android[name]
                status = link(PIPELINE, native_line, policy)
            write(f"| {link(CONFIG, line, name)} | {status} | {NOTES.get(name, '')} |")
        write()
        write("## Source symbols")
        write()
        write("Open [MANAGER_SYMBOLS.tsv](MANAGER_SYMBOLS.tsv) and filter the `services` column for the process "
              "name. Each row contains the source side, file, line, kind, scope, symbol, type, signature, and "
              "the start of its declaration. Shared files carry multiple service names. Android thread "
              "entry points and their locals carry the service name alongside `manager`.")
        write()
        write("The dump indexes the source selections below, including all registered entries, commented-out "
              "declarations, Android implementations, and related partial or platform-specific implementations. "
              "It includes parser-recognized macros, types, functions, "
              "parameters, globals, fields, enum values, and locals. Preprocessor branches are indexed from source. "
              "External libraries, tests, transitive dependencies outside the selections, and symbols the parser "
              "cannot resolve are outside the inventory. See [BIT_PERFECT_SPEC.md](BIT_PERFECT_SPEC.md) for "
              "the existing stock-to-Android parity mappings.")
        write()
        for service, sides in sections.items():
            write(f"### {service}")
            write()
            for side, files in sides.items():
                sources = ", ".join(link(file, label=file) for file in files) if files else "No corresponding source selected"
                write(f"- **{side.title()} ({counts[service][side]:,} symbols)** — {sources}")
            write()
        write("Regenerate with `python3 android_native/tools/dump_manager_inventory.py` and Universal Ctags with JSON support.")


def get_tags(ctags, paths):
    result = subprocess.run(
        [ctags, "--options=NONE", "--output-format=json", "--fields=+nKS", "--sort=no",
         "--kinds-C=+lpxzD", "--kinds-C++=+lpxzADNZ", "--kinds-Python=+lz",
         "--map-C=+.cl", "--map-Python=+.pyx", "-f", "-", *paths],
        cwd=ROOT, check=True, text=True, stdout=subprocess.PIPE,
    )
    for line in result.stdout.splitlines():
        tag = json.loads(line)
        if tag["_type"] == "tag" and tag.get("line") and "nameref" not in tag:
            yield tag


def python_bindings(path):
    class Bindings(ast.NodeVisitor):
        def __init__(self):
            self.scope = []
            self.tags = {}

        def add(self, node, kind, name, scope=None):
            if scope is None:
                scope = ".".join(item[0] for item in self.scope)
            self.tags.setdefault((kind, scope, name), {
                "path": path, "line": node.lineno, "kind": kind, "scope": scope, "name": name,
            })

        def visit_ClassDef(self, node):
            self.scope.append((node.name, "member"))
            self.generic_visit(node)
            self.scope.pop()

        def visit_FunctionDef(self, node):
            self.scope.append((node.name, "local"))
            self.generic_visit(node)
            self.scope.pop()

        visit_AsyncFunctionDef = visit_FunctionDef

        def visit_Lambda(self, node):
            self.scope.append((f"<lambda@{node.lineno}>", "local"))
            self.generic_visit(node)
            self.scope.pop()

        def visit_ListComp(self, node):
            self.scope.append((f"<comprehension@{node.lineno}>", "local"))
            self.generic_visit(node)
            self.scope.pop()

        visit_DictComp = visit_SetComp = visit_GeneratorExp = visit_ListComp

        def visit_Name(self, node):
            if isinstance(node.ctx, ast.Store):
                self.add(node, self.scope[-1][1] if self.scope else "variable", node.id)

        def visit_arg(self, node):
            if self.scope:
                self.add(node, "parameter", node.arg)

        def visit_Attribute(self, node):
            if (isinstance(node.ctx, ast.Store) and isinstance(node.value, ast.Name)
                    and node.value.id in {"self", "cls"}):
                classes = [index for index, (_, kind) in enumerate(self.scope) if kind == "member"]
                if classes:
                    scope = ".".join(item[0] for item in self.scope[:classes[-1] + 1])
                    self.add(node, "member", node.attr, scope)
            self.generic_visit(node)

    visitor = Bindings()
    visitor.visit(ast.parse((ROOT / path).read_text(encoding="utf-8")))
    return visitor.tags


def symbol_services(services, tag, android):
    if tag["path"] not in {PIPELINE, ANDROID + "pipeline.hpp"}:
        return services
    match = re.search(r"(?:^|::)thread_(\w+)(?:$|::)", tag.get("scope", ""))
    thread = match[1] if match else tag["name"].removeprefix("thread_")
    if thread not in android:
        return services
    return services | {thread} | {name for name, host in MERGED.items() if host == thread}


def write_symbols(path, ctags, sections, android):
    counts = defaultdict(lambda: defaultdict(int))
    index = defaultdict(set)
    for service, sides in sections.items():
        for side, files in sides.items():
            for file in files:
                index[side, file].add(service)

    paths = sorted({file for _, file in index})
    tagged = defaultdict(list)
    for tag in get_tags(ctags, paths):
        tagged[tag["path"]].append(tag)
    for file in paths:
        if file.endswith(".py"):
            existing = {(tag["kind"], tag.get("scope", ""), tag["name"]) for tag in tagged[file]}
            tagged[file].extend(tag for key, tag in python_bindings(file).items() if key not in existing)

    with path.open("w", encoding="utf-8", newline="") as out:
        writer = csv.writer(out, delimiter="\t", lineterminator="\n")
        writer.writerow(("services", "side", "file", "line", "kind", "scope", "name", "type", "signature", "source"))
        for (side, file), services in sorted(index.items(), key=lambda entry: (entry[0][0] != "stock", entry[0][1])):
            lines = (ROOT / file).read_text(encoding="utf-8", errors="replace").splitlines()
            seen = set()
            for tag in sorted(tagged[file], key=lambda item: (item["line"], item.get("scope", ""), item["name"])):
                signature = tag.get("signature", "")
                scope = tag.get("scope", "")
                symbol = (tag["line"], tag["kind"], scope, tag["name"], signature)
                if symbol in seen:
                    continue
                seen.add(symbol)
                line = " ".join(lines[tag["line"] - 1].split())
                prefix = line if len(line) <= 180 else line[:177] + "..."
                kind = tag["kind"]
                if kind in {"member", "variable", "local"} and (
                        re.search(r"\b(?:constexpr|consteval)\b", line) or
                        (kind == "variable" and file.endswith(".py") and tag["name"].isupper())):
                    kind = "constant"
                assigned = symbol_services(services, tag, android)
                for service in assigned:
                    counts[service][side] += 1
                writer.writerow((",".join(sorted(assigned)), side, file, tag["line"], kind,
                                 scope, tag["name"], tag.get("typeref", "").removeprefix("typename:"),
                                 signature, prefix))
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ctags", default="ctags", help="Universal Ctags executable with JSON support")
    args = parser.parse_args()
    stock_src = (ROOT / CONFIG).read_text(encoding="utf-8")
    stock = list(stock_processes(stock_src))
    commented = list(commented_processes())
    android = android_registrations()
    stock_names = {row[0] for row in stock} | {name for name, _ in commented}
    missing_sources = (stock_names | android.keys() | MERGED.keys()) - SOURCES.keys()
    if missing_sources:
        parser.error(f"Update SOURCES for: {', '.join(sorted(missing_sources))}")
    sections = {
        name: {"stock": source_files(stock_paths), "android": source_files(native_paths)}
        for name, (stock_paths, native_paths) in sorted(SOURCES.items())
    }
    output = ROOT / "android_native"
    counts = write_symbols(output / "MANAGER_SYMBOLS.tsv", args.ctags, sections, android)
    write_matrix(output / "MANAGER_INVENTORY.md", stock, commented, android, sections, counts)


if __name__ == "__main__":
    main()
