const status = document.getElementById('status');

function fail(error) {
  status.hidden = false;
  status.textContent = `Unable to start the demo: ${error.message || error}. Reload to retry.`;
  console.error(error);
}

async function main() {
  const demoBase = new URL('./', location.href);
  const siteRoot = new URL('./', import.meta.url);

  const [{ loadBox3DWasm }, { BoobaTerminal, installActionBar }] = await Promise.all([
    import(new URL('box3d/box3d-shim.js', siteRoot).href),
    import(new URL('booba/booba.js', demoBase).href),
  ]);

  await loadBox3DWasm(new URL('box3d/box3d.wasm', siteRoot));

  const go = new Go();
  const response = await fetch(new URL('app.wasm', demoBase));
  if (!response.ok) {
    throw new Error(`WASM download returned ${response.status}`);
  }
  const { instance } = await WebAssembly.instantiate(await response.arrayBuffer(), go.importObject);
  go.run(instance).catch(fail);

  const terminal = new BoobaTerminal('terminal-container', { allowOSC7501Actions: true });
  await terminal.init();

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

  terminal.connectWasm();
  terminal.focus();
  status.hidden = true;
}

main().catch(fail);
