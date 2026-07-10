<!-- src/components/ReplayPanel.svelte -->
<script>
  import { status, activeFile, lastError, conflict, logs, joints, jointHistory, progress, elapsed, duration } from '../store.js';

  const JOINT_KEYS = ['L_ShP','L_ShR','L_ElP','L_ElY','R_ShP','R_ShR','R_ElP','R_ElY'];
  const COLORS = ['#4af','#f84','#4f8','#f4f','#8af','#fa4','#8f4','#f88'];

  async function activate() {
    await fetch('/api/activate', { method: 'POST' });
  }

  async function stop() {
    await fetch('/api/stop', { method: 'POST' });
  }

  async function goHome() {
    await fetch('/api/home', { method: 'POST' });
  }

  async function deactivate() {
    await fetch('/api/deactivate', { method: 'POST' });
  }

  function sparkline(key) {
    const h = $jointHistory;
    if (h.length < 2) return '';
    const mn = -2, mx = 2, w = 120, ht = 32;
    return h.map((p, i) => {
      const x = (i / (h.length - 1)) * w;
      const y = ht - ((( p[key] ?? 0) - mn) / (mx - mn)) * ht;
      return `${x},${y}`;
    }).join(' ');
  }

  let logEl;
  $: if (logEl && $logs) setTimeout(() => { if (logEl) logEl.scrollTop = logEl.scrollHeight; }, 0);
</script>

<section class="replay-panel">
  <div class="header">
    <span class="title">
      {#if $status === 'not_activated'}⚪ Chưa kích hoạt{:else if $status === 'activating'}🟡 Đang kích hoạt...{:else if $status === 'idle'}🟢 Sẵn sàng{:else if $status === 'running'}🔵 Đang chạy{:else if $status === 'going_home'}🟠 Về Home{:else if $status === 'done'}✅ Hoàn thành{:else if $status === 'error'}❌ Lỗi{/if}
      {#if $activeFile}: <em>{$activeFile}</em>{/if}
    </span>
    <div class="buttons">
      {#if $status === 'not_activated'}
        <button class="btn-activate" on:click={activate}>⚡ Kích hoạt</button>
      {/if}
      {#if $status === 'idle'}
        <button class="btn-home" on:click={goHome}>♲ Home</button>
      {/if}
      {#if $status === 'running' || $status === 'going_home'}
        <button class="btn-stop" on:click={stop}>■ Stop</button>
      {/if}
      {#if $status === 'idle' || $status === 'error'}
        <button class="btn-deactivate" on:click={deactivate}>⏻ Tắt</button>
      {/if}
    </div>
  </div>

  {#if $duration > 0}
  <div class="progress-wrap">
    <div class="progress-bar" style="width: {$progress * 100}%"></div>
    <span class="progress-text">{$elapsed.toFixed(1)}s / {$duration.toFixed(1)}s</span>
  </div>
  {/if}

  {#if $conflict && $status === 'not_activated'}
  <div class="warning-box">⚠ {$conflict}</div>
  {/if}

  {#if $lastError}
  <div class="error-box">{$lastError}</div>
  {/if}

  {#if $logs.length > 0}
  <div class="log-box" bind:this={logEl}>
    {#each $logs as line}
      <div class="log-line" class:err={line.startsWith('[ERROR') || line.startsWith('❌')}
           class:info={line.startsWith('[INFO')}>{line}</div>
    {/each}
  </div>
  {/if}

  {#if $jointHistory.length > 1}
  <div class="joints-grid">
    {#each JOINT_KEYS as key, i}
    <div class="joint-row">
      <span class="joint-label" style="color:{COLORS[i]}">{key}</span>
      <svg width="120" height="32" viewBox="0 0 120 32">
        <line x1="0" y1="16" x2="120" y2="16" stroke="#333" stroke-width="0.5" stroke-dasharray="3,3"/>
        <polyline points={sparkline(key)} fill="none" stroke={COLORS[i]} stroke-width="1.5" />
      </svg>
      <span class="joint-val">{($joints[key] ?? 0).toFixed(3)}</span>
    </div>
    {/each}
  </div>
  {/if}
</section>

<style>
  .replay-panel { margin-top: 16px; }
  .header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 8px; }
  .title { font-size: 0.95em; }
  em { font-style: normal; color: #4af; }
  .buttons { display: flex; gap: 6px; }
  .btn-activate { background: #264; color: #fff; border: none; border-radius: 4px; padding: 6px 14px; cursor: pointer; }
  .btn-home { background: #346; color: #fff; border: none; border-radius: 4px; padding: 6px 14px; cursor: pointer; }
  .btn-stop { background: #833; color: #fff; border: none; border-radius: 4px; padding: 6px 14px; cursor: pointer; }
  .btn-deactivate { background: #444; color: #ccc; border: 1px solid #555; border-radius: 4px; padding: 6px 14px; cursor: pointer; }
  .progress-wrap { position: relative; height: 16px; background: #333; border-radius: 8px; margin-bottom: 8px; overflow: hidden; }
  .progress-bar { height: 100%; background: #4af; transition: width 0.1s linear; }
  .progress-text { position: absolute; right: 8px; top: 0; font-size: 0.75em; line-height: 16px; color: #fff; }
  .warning-box { background: #430; border: 1px solid #860; border-radius: 6px; padding: 8px 12px; margin-bottom: 8px; font-size: 0.85em; color: #fb0; }
  .error-box { background: #400; border: 1px solid #800; border-radius: 6px; padding: 8px 12px; margin-bottom: 8px; font-size: 0.85em; color: #f66; }
  .log-box { background: #111; border: 1px solid #333; border-radius: 6px; padding: 8px; height: 140px; overflow-y: auto; font-family: monospace; font-size: 0.8em; }
  .log-line { color: #aaa; margin: 1px 0; }
  .log-line.err { color: #f66; }
  .log-line.info { color: #4af; }
  .joints-grid { margin-top: 10px; display: grid; grid-template-columns: 1fr 1fr; gap: 4px 16px; }
  .joint-row { display: flex; align-items: center; gap: 6px; }
  .joint-label { font-size: 0.75em; width: 38px; font-family: monospace; }
  .joint-val { font-size: 0.75em; font-family: monospace; color: #aaa; width: 48px; }
</style>
