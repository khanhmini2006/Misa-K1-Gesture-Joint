<!-- src/components/FileList.svelte -->
<script>
  import { files, status, activeFile, lastError, duration, resetReplay } from '../store.js';

  async function playFile(f) {
    if ($status === 'running') return;
    resetReplay();
    status.set('running');  // optimistic lock — block other play buttons immediately
    duration.set(f.duration || 0);
    activeFile.set(f.name);
    const r = await fetch(`/api/run/${encodeURIComponent(f.name)}`, { method: 'POST' });
    if (!r.ok) {
      const err = await r.json();
      status.set('error');
      lastError.set(err.detail || `HTTP ${r.status}`);
      duration.set(0);
      activeFile.set(null);
    }
  }

  async function deleteFile(name) {
    if (!confirm(`Xóa ${name}?`)) return;
    await fetch(`/api/files/${encodeURIComponent(name)}`, { method: 'DELETE' });
    files.update(list => list.filter(f => f.name !== name));
  }

  function formatSize(bytes) {
    return bytes < 1024 ? `${bytes}B` : `${(bytes/1024).toFixed(1)}KB`;
  }

  function formatDuration(s) {
    return s ? `${s.toFixed(1)}s` : '?';
  }
</script>

<section class="file-list">
  <h3>📋 File đã lưu</h3>
  {#if $files.length === 0}
    <p class="empty">Chưa có file nào. Upload JSON để bắt đầu.</p>
  {:else}
    {#each $files as f}
      <div class="file-row" class:active={$activeFile === f.name}>
        <span class="name">{f.name}</span>
        <span class="meta">{formatDuration(f.duration)} · {formatSize(f.size)}</span>
        <div class="actions">
          <button class="btn-play" disabled={$status === 'running'} on:click={() => playFile(f)}>▶</button>
          <button class="btn-del" disabled={$status === 'running' && $activeFile === f.name} on:click={() => deleteFile(f.name)}>🗑</button>
        </div>
      </div>
    {/each}
  {/if}
</section>

<style>
  .file-list { margin-top: 16px; }
  h3 { margin: 0 0 10px; font-size: 1em; color: #ccc; }
  .empty { color: #777; font-size: 0.9em; }
  .file-row { display: flex; align-items: center; gap: 8px; padding: 8px 10px; border-radius: 6px; border: 1px solid #333; margin-bottom: 6px; transition: background 0.15s; }
  .file-row.active { border-color: #4af; background: rgba(64,170,255,.06); }
  .name { flex: 1; font-size: 0.9em; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
  .meta { font-size: 0.8em; color: #888; white-space: nowrap; }
  .actions { display: flex; gap: 4px; }
  button { padding: 4px 10px; border: none; border-radius: 4px; cursor: pointer; }
  .btn-play { background: #2a6; color: #fff; }
  .btn-play:disabled { background: #444; color: #777; cursor: not-allowed; }
  .btn-del { background: #622; color: #fff; }
  .btn-del:disabled { background: #444; color: #777; cursor: not-allowed; }
</style>
