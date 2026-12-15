const status = document.getElementById('status');

function fail(error) {
  status.hidden = false;
  status.textContent = `Unable to start the demo: ${error.message || error}. Reload to retry.`;
  console.error(error);
}

async function compileWasm(url) {
  if (typeof WebAssembly.compileStreaming === 'function') {
    try {
      return await WebAssembly.compileStreaming(fetch(url));
    } catch {}
  }
  const response = await fetch(url);
  if (!response.ok) {
    throw new Error(`WASM download returned ${response.status}`);
  }
  return WebAssembly.compile(await response.arrayBuffer());
}

async function main() {
  const demoBase = new URL('./', location.href);
  const siteRoot = new URL('./', import.meta.url);

  const [{ loadBox3DWasm }, { BoobaTerminal, installActionBar }] = await Promise.all([
    import(new URL('box3d/box3d-shim.js', siteRoot).href),
    import(new URL('booba/booba.js', demoBase).href),
  ]);

  // Open ntwebterm BEFORE starting Go so ghosttyKittySharedMemory is installed,
  // terminal cell pixel metrics are measured, and connectWasm() answers ntpicture's
  // 250 ms Kitty graphics probe on the very first poll without GPU init contention.
  const terminal = new BoobaTerminal('terminal-container', { allowOSC7501Actions: true });
  const [, appModule] = await Promise.all([
    loadBox3DWasm(new URL('box3d/box3d.wasm', siteRoot)),
    compileWasm(new URL('app.wasm', demoBase)),
    terminal.init(),
  ]);

  const bar = document.getElementById('actions');
  if (bar) {
    terminal.setActionKeyEncoder({
      canEncode: (gesture) => terminal.encodeKey(gesture) !== null,
      encode: (gesture) => terminal.encodeKey(gesture),
    });
    const fit = () => terminal.fitAddon?.fit();
    installActionBar(terminal.actions, {
      parent: bar,
      openKeyboard: () => terminal.focus(),
      onLayout: () => {
        fit();
        setTimeout(fit, 150);
      },
    });
  }

  const go = new Go();
  const instance = await WebAssembly.instantiate(appModule, go.importObject);
  go.run(instance).catch(fail);

  terminal.connectWasm();
  terminal.focus();
  status.hidden = true;
}

main().catch(fail);
