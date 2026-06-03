<!-- src/App.svelte -->
<script>
  import { onMount, onDestroy } from 'svelte';
  import {
    files, status, activeFile, lastError, conflict,
    startElapsedTimer, stopElapsedTimer,
    pushLog, pushJoints, resetReplay
  } from './store.js';
  import UploadZone from './components/UploadZone.svelte';
  import FileList from './components/FileList.svelte';
  import ReplayPanel from './components/ReplayPanel.svelte';

  let ws;

  async function loadFiles() {
    const r = await fetch('/api/files');
    const data = await r.json();
    files.set(data.files);
  }

  function connectWS() {
    const proto = location.protocol === 'https:' ? 'wss' : 'ws';
    ws = new WebSocket(`${proto}://${location.host}/ws`);

    ws.onmessage = (e) => {
      const msg = JSON.parse(e.data);
      if (msg.type === 'log') {
        pushLog(msg.text);
        if (msg.text.includes('Phase 2: playing')) startElapsedTimer();
        if (msg.text.includes('[DONE]') || msg.text.includes('STOPPED') || msg.text.includes('Done.')) {
          stopElapsedTimer();
          status.set(msg.text.includes('STOPPED') ? 'idle' : 'done');
        }
      } else if (msg.type === 'joints') {
        pushJoints(msg);
      } else if (msg.type === 'error') {
        pushLog(msg.text);
        lastError.set(msg.text);
        status.set('error');
        stopElapsedTimer();
      } else if (msg.type === 'status') {
        status.set(msg.status);
        activeFile.set(msg.active_file);
        if (msg.last_error != null) lastError.set(msg.last_error);
        if (msg.conflict != null) conflict.set(msg.conflict);
      }
    };

    ws.onclose = () => setTimeout(connectWS, 3000);
  }

  onMount(async () => {
    await loadFiles();
    connectWS();
  });

  onDestroy(() => ws?.close());
</script>

<main>
  <header>
    <h1>🤖 Gesture Replay</h1>
    <span class="badge" class:running={$status === 'running'}
          class:done={$status === 'done'} class:error={$status === 'error'}>
      {$status}
    </span>
  </header>
  <UploadZone />
  <FileList />
  <ReplayPanel />
</main>

<style>
  :global(body) { margin: 0; background: #1a1a1a; color: #ddd; font-family: system-ui, sans-serif; }
  main { max-width: 640px; margin: 0 auto; padding: 16px; }
  header { display: flex; align-items: center; gap: 12px; margin-bottom: 16px; }
  h1 { margin: 0; font-size: 1.3em; }
  .badge { padding: 3px 10px; border-radius: 12px; font-size: 0.8em; background: #333; }
  .badge.running { background: #2a6; color: #fff; }
  .badge.done { background: #246; color: #fff; }
  .badge.error { background: #622; color: #fff; }
</style>
