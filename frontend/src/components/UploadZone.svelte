<!-- src/components/UploadZone.svelte -->
<script>
  import { files } from '../store.js';

  let dragging = false;
  let uploadMsg = '';
  let uploadError = '';

  async function uploadFile(file) {
    if (!file || !file.name.endsWith('.json')) {
      uploadError = 'Chỉ chấp nhận file .json';
      return;
    }
    uploadError = '';
    uploadMsg = `Đang upload ${file.name}...`;
    const fd = new FormData();
    fd.append('file', file);
    try {
      const r = await fetch('/api/upload', { method: 'POST', body: fd });
      if (!r.ok) {
        const e = await r.json();
        throw new Error(e.detail || 'Upload thất bại');
      }
      uploadMsg = `✅ ${file.name} đã upload`;
      const r2 = await fetch('/api/files');
      const data = await r2.json();
      files.set(data.files);
    } catch (e) {
      uploadError = e.message;
      uploadMsg = '';
    }
  }

  function onDrop(e) {
    e.preventDefault();
    dragging = false;
    const file = e.dataTransfer?.files[0];
    if (file) uploadFile(file);
  }

  function onFileInput(e) {
    uploadFile(e.target.files[0]);
    e.target.value = '';
  }
</script>

<section role="region" aria-label="Upload JSON" class="upload-zone" class:dragging
  on:dragover|preventDefault={() => dragging = true}
  on:dragleave={() => dragging = false}
  on:drop={onDrop}>
  <label>
    <input type="file" accept=".json" on:change={onFileInput} style="display:none" />
    <span>📁 Kéo thả file JSON vào đây hoặc <u>click để chọn</u></span>
  </label>
  {#if uploadMsg}<p class="msg ok">{uploadMsg}</p>{/if}
  {#if uploadError}<p class="msg err">{uploadError}</p>{/if}
</section>

<style>
  .upload-zone { border: 2px dashed #555; border-radius: 8px; padding: 24px; text-align: center; cursor: pointer; transition: border-color 0.2s, background 0.2s; }
  .upload-zone.dragging { border-color: #4af; background: rgba(64,170,255,.08); }
  label { cursor: pointer; }
  .msg { margin: 8px 0 0; font-size: 0.9em; }
  .ok { color: #4f4; }
  .err { color: #f44; }
</style>
