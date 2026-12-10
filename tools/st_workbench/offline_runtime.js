function createOfflineRuntime(workerSource, embeddedWasm, sample, projects) {
  const requests = new Map();
  let worker, workerUrl, sequence = 0;

  function releaseUrl() {
    if (workerUrl) URL.revokeObjectURL(workerUrl);
    workerUrl = undefined;
  }

  function fail(message) {
    worker?.terminate();
    worker = undefined;
    releaseUrl();
    for (const waiting of requests.values()) {
      clearTimeout(waiting.timeout);
      waiting.reject(new Error(message));
    }
    requests.clear();
  }

  async function request(route, data) {
    let wasmBinary;
    if (!worker) {
      const raw = atob(embeddedWasm);
      const bytes = new Uint8Array(raw.length);
      for (let i = 0; i < raw.length; i++) bytes[i] = raw.charCodeAt(i);
      wasmBinary = bytes.buffer;
      workerUrl = URL.createObjectURL(new Blob([workerSource], { type: "text/javascript" }));
      try {
        worker = new Worker(workerUrl);
      } catch (error) {
        releaseUrl();
        throw error;
      }
      worker.onerror = event => {
        event.preventDefault();
        fail(event.message || "WebAssembly 工作线程异常");
      };
      worker.onmessageerror = () => fail("无法读取 WebAssembly 工作线程回复");
      worker.onmessage = ({ data: { id, reply, error } }) => {
        releaseUrl();
        if (error) {
          fail(error);
          return;
        }
        const waiting = requests.get(id);
        if (!waiting) return;
        requests.delete(id);
        clearTimeout(waiting.timeout);
        waiting.resolve(reply);
      };
    }
    return new Promise((resolve, reject) => {
      const id = ++sequence;
      const timeout = setTimeout(() => fail("WebAssembly 执行超时，请重新编译"), 20_000);
      requests.set(id, { resolve, reject, timeout });
      try {
        worker.postMessage({ id, route, data, wasmBinary }, wasmBinary ? [wasmBinary] : []);
      } catch (error) {
        fail(error.message);
      }
    });
  }

  return { sample, projects, request };
}
