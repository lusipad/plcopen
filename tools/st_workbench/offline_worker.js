const encoder = new TextEncoder();
let wasmModule, session = null, sessionSequence = 0;

function rejected(message, state) {
  return { ok: false, state, diagnostics: [{ line: 0, column: 0, message }] };
}

function execute(module, route, data) {
  const compiling = route === "compile";
  if (!compiling && (session === null || data.session !== session))
    return rejected("调试会话已关闭，请重新编译。", "closed");
  const text = compiling ? data.source : data.command;
  const bytes = encoder.encode(text);
  if (bytes.length > (compiling ? 65_536 : 127))
    return rejected(compiling ? "ST 源码最长 64 KiB。" : "调试命令过长。");
  const buffer = module._plcopen_demo_buffer();
  module.HEAPU8.set(bytes, buffer);
  const response = compiling ? module._plcopen_demo_compile(bytes.length)
                             : module._plcopen_demo_command(bytes.length);
  const reply = JSON.parse(module.UTF8ToString(response));
  if (compiling) {
    session = reply.ok ? ++sessionSequence : null;
    if (reply.ok) reply.session = session;
  } else if (text === "quit") {
    session = null;
  }
  return reply;
}

self.onmessage = async ({ data: { id, route, data, wasmBinary } }) => {
  try {
    if (!wasmModule) wasmModule = createPlcopenModule({ wasmBinary });
    const reply = execute(await wasmModule, route, data);
    self.postMessage({ id, reply });
  } catch (error) {
    self.postMessage({ id, error: String(error.message || error) });
  }
};
