// src/store.js
import { writable, derived } from 'svelte/store';

export const files = writable([]);
export const status = writable('not_activated');
export const activeFile = writable(null);
export const lastError = writable(null);
export const conflict = writable(null);
export const logs = writable([]);
export const joints = writable({});
export const jointHistory = writable([]);
export const elapsed = writable(0);
export const duration = writable(0);

export const progress = derived(
  [elapsed, duration],
  ([$e, $d]) => $d > 0 ? Math.min($e / $d, 1) : 0
);

let _elapsedTimer = null;

export function startElapsedTimer() {
  stopElapsedTimer();
  elapsed.set(0);
  _elapsedTimer = setInterval(() => elapsed.update(n => n + 0.1), 100);
}

export function stopElapsedTimer() {
  if (_elapsedTimer) { clearInterval(_elapsedTimer); _elapsedTimer = null; }
}

export function resetReplay() {
  stopElapsedTimer();
  elapsed.set(0);
  status.set('not_activated');
  lastError.set(null);
  conflict.set(null);
  logs.set([]);
  joints.set({});
  jointHistory.set([]);
}

export function pushLog(text) {
  logs.update(l => [...l.slice(-200), text]);
}

export function pushJoints(data) {
  joints.set(data);
  jointHistory.update(h => [...h.slice(-59), data]);
}
