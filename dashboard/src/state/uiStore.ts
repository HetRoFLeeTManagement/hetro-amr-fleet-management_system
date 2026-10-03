import { create } from 'zustand';
import type { Pose } from '../core/models';

export type DevTool = 'goal' | 'pose';
/** A pose being composed in the Developer panel (dashboard frame). `src` says who set it last. */
export type DevDraft = Pose & { src: 'map' | 'form' };

interface UiState {
  selected: string[];
  draft: string[];
  mapSelectMode: boolean;
  composerOpen: boolean;
  devOpen: boolean;
  setDevOpen(on: boolean): void;
  devRobot: string | null;
  devTool: DevTool;
  devDrawing: boolean;
  devDraft: DevDraft | null;
  setDevRobot(id: string): void;
  setDevTool(tool: DevTool): void;
  setDevDrawing(on: boolean): void;
  setDevDraft(d: DevDraft | null): void;
  hoverNode: string | null;
  focusedTaskId: string | null;
  layers: { labels: boolean; paths: boolean };
  toggleSelected(id: string): void;
  setSelected(ids: string[]): void;
  toggleDraftNode(id: string): void;
  moveDraft(i: number, delta: number): void;
  removeDraftAt(i: number): void;
  clearDraft(): void;
  setMapSelectMode(on: boolean): void;
  setComposerOpen(on: boolean): void;
  setHoverNode(id: string | null): void;
  setFocusedTask(id: string | null): void;
  toggleLayer(name: 'labels' | 'paths'): void;
}

export const useUi = create<UiState>(set => ({
  selected: [],
  draft: [],
  mapSelectMode: false,
  composerOpen: false,
  devOpen: false,
  setDevOpen: on => set(on ? { devOpen: true, composerOpen: false, mapSelectMode: false, draft: [] } : { devOpen: false, devDrawing: false, devDraft: null }),
  devRobot: null,
  devTool: 'goal',
  devDrawing: false,
  devDraft: null,
  setDevRobot: id => set({ devRobot: id, devDraft: null, devDrawing: false }),
  setDevTool: tool => set({ devTool: tool }),
  setDevDrawing: on => set({ devDrawing: on }),
  setDevDraft: d => set({ devDraft: d }),
  hoverNode: null,
  focusedTaskId: null,
  layers: { labels: true, paths: true },
  toggleSelected: id =>
    set(s => ({ selected: s.selected.includes(id) ? s.selected.filter(x => x !== id) : [...s.selected, id] })),
  setSelected: ids => set({ selected: ids }),
  toggleDraftNode: id =>
    set(s => ({ draft: s.draft.includes(id) ? s.draft.filter(x => x !== id) : [...s.draft, id] })),
  moveDraft: (i, delta) =>
    set(s => {
      const j = i + delta;
      if (j < 0 || j >= s.draft.length) return s;
      const draft = [...s.draft];
      [draft[i], draft[j]] = [draft[j], draft[i]];
      return { draft };
    }),
  removeDraftAt: i => set(s => ({ draft: s.draft.filter((_, k) => k !== i) })),
  clearDraft: () => set({ draft: [] }),
  setMapSelectMode: on => set(on ? { mapSelectMode: true, composerOpen: true } : { mapSelectMode: false }),
  setComposerOpen: on => set(on ? { composerOpen: true } : { composerOpen: false, mapSelectMode: false, draft: [] }),
  setHoverNode: id => set({ hoverNode: id }),
  setFocusedTask: id => set({ focusedTaskId: id }),
  toggleLayer: name => set(s => ({ layers: { ...s.layers, [name]: !s.layers[name] } })),
}));
