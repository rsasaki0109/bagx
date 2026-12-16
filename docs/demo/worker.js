// Web Worker that runs the real bagx CLI inside Pyodide (WebAssembly).
//
// The page posts {id, op, ...} messages; every reply carries the same id.
//   init     -> loads Pyodide + bagx and the optional mcap / ROS1 readers
//   write    -> {name, bytes}: put a bag into the virtual working directory
//   remove   -> {name}
//   read     -> {name}: returns the bytes (for downloads)
//   run      -> {argv, columns}: runs `bagx <argv>` and returns rich HTML
// Files live in /work, which is also the CLI's working directory, so
// `bagx eval sample_bag.db3 --json out.json` behaves as in a shell.

const PYODIDE_VERSION = "0.26.4";
const PYODIDE_BASE = `https://cdn.jsdelivr.net/pyodide/v${PYODIDE_VERSION}/full/`;
// Used when the site was built without a bundled wheel (e.g. a plain local
// `python3 -m http.server` in docs/).
const PYPI_FALLBACK_VERSION = "0.6.0";

importScripts(`${PYODIDE_BASE}pyodide.js`);

let pyodide = null;

function progress(id, message) {
  postMessage({ id, progress: message });
}

async function bundledWheelUrl() {
  // docs.yml builds the wheel of the commit being deployed into wheels/, so
  // the demo always runs the same bagx as the documentation it sits next to.
  try {
    const resp = await fetch("wheels/manifest.json", { cache: "no-cache" });
    if (!resp.ok) return null;
    const manifest = await resp.json();
    return new URL(`wheels/${manifest.bagx}`, self.location.href).href;
  } catch (_) {
    return null;
  }
}

async function init(id) {
  progress(id, "Loading the Python runtime (WebAssembly)…");
  pyodide = await loadPyodide({ indexURL: PYODIDE_BASE });
  progress(id, "Loading numpy, sqlite3 and zstd…");
  await pyodide.loadPackage(["numpy", "sqlite3", "micropip", "zstandard", "ruamel-yaml"], {
    messageCallback: () => {},
  });

  const wheel = await bundledWheelUrl();
  const bagxSpec = wheel ?? `bagx==${PYPI_FALLBACK_VERSION}`;
  progress(id, wheel ? "Installing bagx (this build)…" : `Installing bagx ${PYPI_FALLBACK_VERSION} from PyPI…`);
  pyodide.globals.set("_bagx_spec", bagxSpec);
  await pyodide.runPythonAsync(`
import micropip
await micropip.install(["typer", "rich"])
# deps=False: bagx's pandas/pyarrow are only needed by \`export --format parquet\`,
# and mcap / rosbags declare native compressors that have no WebAssembly build.
await micropip.install(
    [_bagx_spec, "mcap==1.7.0", "mcap-ros2-support==0.7.0", "rosbags==0.11.11"],
    deps=False,
)
`);
  const version = await pyodide.runPythonAsync(SETUP_PY);
  return { version, source: wheel ? "bundled" : "pypi" };
}

// Runs once after install, before bagx.reader is imported (it probes for
// mcap / rosbags at import time).
const SETUP_PY = `
import io, logging, os, shlex, sys, types

def _stub(name, **attrs):
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    sys.modules[name] = mod
    return mod

def _unsupported(what):
    def fail(*args, **kwargs):
        raise RuntimeError(
            f"{what} is not available in the browser demo; run the CLI locally (pip install bagx)"
        )
    return fail

# rosbags / mcap import these native modules but only call them for
# lz4-compressed chunks or rosbag2 directories; uncompressed, bz2 and zstd
# bags never touch them.
_lz4 = _stub("lz4")
_lz4.frame = _stub("lz4.frame", decompress=_unsupported("LZ4 decompression"),
                   compress=_unsupported("LZ4 compression"))
_stub("apsw")
_stub("backports")
_stub("backports.zstd")

os.makedirs("/work", exist_ok=True)
os.chdir("/work")
os.environ["FORCE_COLOR"] = "1"
os.environ["TERM"] = "xterm-256color"

from rich.console import Console
from rich.terminal_theme import MONOKAI
from rich.text import Text
import bagx
import bagx.cli as _cli

_BLOCKED = {
    "ask": "\`bagx ask\` calls an LLM API, which needs an API key and a server; run it locally.",
    "mcp": "\`bagx mcp\` starts a stdio server; run it locally (claude mcp add bagx -- bagx mcp).",
}

def _wants_json(argv):
    for i, arg in enumerate(argv):
        if arg in ("--format", "-f") and i + 1 < len(argv):
            return argv[i + 1] == "json"
        if arg.startswith("--format="):
            return arg.split("=", 1)[1] == "json"
    return False

def _run_bagx(argv_line, columns):
    argv = shlex.split(argv_line)
    if argv and argv[0] == "bagx":
        argv = argv[1:]
    if not argv:
        argv = ["--help"]
    os.environ["COLUMNS"] = str(columns)
    buf = io.StringIO()
    old_out, old_err = sys.stdout, sys.stderr
    sys.stdout = sys.stderr = buf
    # basicConfig binds the stream it sees first; reset so each run logs here.
    for handler in list(logging.root.handlers):
        logging.root.removeHandler(handler)
    _cli.console = Console(force_terminal=True, width=columns, color_system="truecolor")
    code = 0
    try:
        if argv[0] in _BLOCKED:
            print(_BLOCKED[argv[0]])
            code = 2
        elif argv[0] == "export" and "--help" not in argv and not _wants_json(argv):
            print("Parquet export needs pyarrow, which has no WebAssembly build here.")
            print("Add --format json in the playground, or run the CLI locally for Parquet.")
            code = 2
        else:
            result = _cli.app(argv, prog_name="bagx", standalone_mode=False)
            code = result if isinstance(result, int) else 0
    except SystemExit as e:
        code = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
    except Exception as e:
        # Typer vendors click in recent releases, so match its exceptions by
        # shape: usage errors know how to print themselves.
        if callable(getattr(e, "show", None)) and hasattr(e, "exit_code"):
            e.show(file=buf)
            code = e.exit_code
        elif type(e).__name__ == "Abort":
            code = 1
        else:
            import traceback
            traceback.print_exc(file=buf)
            code = 1
    finally:
        sys.stdout, sys.stderr = old_out, old_err
    html_console = Console(record=True, file=io.StringIO(), width=columns,
                           force_terminal=True, color_system="truecolor")
    html_console.print(Text.from_ansi(buf.getvalue()), end="", soft_wrap=True)
    html = html_console.export_html(theme=MONOKAI, inline_styles=True, code_format="{code}")
    return code, html

def _list_files():
    out = []
    for root, dirs, files in os.walk("/work"):
        dirs.sort()
        for name in sorted(files):
            path = os.path.join(root, name)
            out.append([os.path.relpath(path, "/work"), os.path.getsize(path)])
    return out

def _remove(rel):
    path = os.path.join("/work", rel)
    os.remove(path)
    parent = os.path.dirname(path)
    while parent != "/work" and not os.listdir(parent):
        os.rmdir(parent)
        parent = os.path.dirname(parent)

bagx.__version__
`;

async function run(argv, columns) {
  pyodide.globals.set("_argv_line", argv);
  pyodide.globals.set("_columns", columns);
  const result = await pyodide.runPythonAsync(`_run_bagx(_argv_line, _columns)`);
  const [code, html] = result.toJs();
  result.destroy();
  return { code, html };
}

function listFiles() {
  const proxy = pyodide.runPython("_list_files()");
  const files = proxy.toJs().map(([name, size]) => ({ name, size }));
  proxy.destroy();
  return files;
}

// A path inside /work as listed by _list_files (sub-directories allowed).
function workPath(rel) {
  const parts = String(rel).split("/").filter((p) => p && p !== ".");
  if (!parts.length || parts.includes("..")) throw new Error(`bad path ${rel}`);
  return parts.join("/");
}

function safeName(name) {
  const cleaned = String(name).split(/[\\/]/).pop().replace(/[^A-Za-z0-9._-]/g, "_");
  return cleaned && cleaned !== "." && cleaned !== ".." ? cleaned : "bag";
}

self.onmessage = async (event) => {
  const { id, op } = event.data;
  try {
    let result;
    if (op === "init") {
      result = await init(id);
      result.files = listFiles();
    } else if (op === "write") {
      const name = safeName(event.data.name);
      pyodide.FS.writeFile(`/work/${name}`, event.data.bytes);
      result = { name, files: listFiles() };
    } else if (op === "remove") {
      pyodide.globals.set("_rel", workPath(event.data.name));
      pyodide.runPython("_remove(_rel)");
      result = { files: listFiles() };
    } else if (op === "read") {
      const bytes = pyodide.FS.readFile(`/work/${workPath(event.data.name)}`);
      postMessage({ id, result: { bytes } }, [bytes.buffer]);
      return;
    } else if (op === "run") {
      result = await run(event.data.argv, event.data.columns);
      result.files = listFiles();
    } else {
      throw new Error(`unknown op ${op}`);
    }
    postMessage({ id, result });
  } catch (e) {
    postMessage({ id, error: String(e && e.message ? e.message : e) });
  }
};
