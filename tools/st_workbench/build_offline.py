"""Embed the native WebAssembly runner and workbench in one offline HTML file."""

import argparse
import base64
import json
from pathlib import Path
import re


HERE = Path(__file__).resolve().parent
PROJECT_IDS = ("normal-machining", "clamp-timeout", "travel-limit")


def source(name):
    return (HERE / name).read_text(encoding="utf-8")


def replace_once(text, original, replacement):
    if text.count(original) != 1:
        raise ValueError(f"Expected one offline bundle entry: {original}")
    return text.replace(original, replacement, 1)


def script_literal(value):
    # Keep data and generated glue from ending an inline script element.
    return json.dumps(value, ensure_ascii=True).replace("<", "\\u003c")


def bundle(glue, wasm):
    if not wasm.startswith(b"\x00asm\x01\x00\x00\x00"):
        raise ValueError("Expected a WebAssembly v1 module from the PLCopen build.")
    worker = glue + "\n" + source("offline_worker.js")
    projects = {
        project_id: json.loads(source(f"projects/{project_id}.plcopen.json"))
        for project_id in PROJECT_IDS
    }
    payload = ",\n".join(script_literal(item) for item in (
        worker, base64.b64encode(wasm).decode("ascii"), source("demo_sample.st"), projects,
    ))
    runtime = source("offline_runtime.js") + f"\nglobalThis.plcopenOfflineRuntime = createOfflineRuntime({payload});"
    view = replace_once(source("demo_view.js"), "export class GantryView", "class GantryView")
    app = replace_once(source("demo.js"), 'import { GantryView } from "./demo_view.js";', "")
    css = source("demo.css")
    if re.search(r"</script", runtime + view + app, re.IGNORECASE) or re.search(r"</style", css, re.IGNORECASE):
        raise ValueError("Unexpected closing tag in inline frontend assets.")
    html = replace_once(source("demo.html"), '<link rel="stylesheet" href="demo.css">', f"<style>\n{css}\n</style>")
    html = replace_once(html, "正在连接本机运行器", "正在初始化 WebAssembly")
    html = replace_once(html, "本地仿真 · 1 ms 虚拟周期", "浏览器内核 · WebAssembly · 1 ms 虚拟周期")
    return replace_once(html, '<script type="module" src="demo.js"></script>',
                        f'<script type="module">\n{runtime}\n{view}\n{app}\n</script>')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--glue", required=True, type=Path, help="Emscripten JavaScript glue")
    parser.add_argument("--wasm", required=True, type=Path, help="Compiled PLCopen WebAssembly module")
    parser.add_argument("--output", required=True, type=Path, help="Standalone HTML output")
    args = parser.parse_args()
    try:
        html = bundle(args.glue.read_text(encoding="utf-8"), args.wasm.read_bytes())
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_bytes(html.encode("utf-8"))
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(args.output)


if __name__ == "__main__":
    main()
