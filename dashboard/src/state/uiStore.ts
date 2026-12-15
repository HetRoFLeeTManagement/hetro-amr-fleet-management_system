import { create } from 'zustand';
import type { Pose } from '../core/models';

export type DevTool = 'goal' | 'pose';
/** single: 1 node = 1 task · multi: N nodes = N tasks · route: N nodes = ONE task (one robot, in order) ·
 *  saved: send a saved task set · demo: wms_v2.py tasks · delivery: pick-up + drop-off */
export type ComposeMode = 'single' | 'multi' | 'route' | 'saved' | 'demo' | 'delivery';
/** A pose being composed in the Developer panel (dashboard frame). `src` says who set it last. */
export type DevDraft = Pose & { src: 'map' | 'form' };

interface UiState {
  selected: string[];
  draft: string[];
  /** Task composer: one task for one place, one task per selected place, the wms_v2.py demo list,
   *  or one delivery (draft = [pick-up, drop-off]). */
  composeMode: ComposeMode;
  setComposeMode(mode: ComposeMode): void;
  /** Right panel tab: task cards or the RMF activity feed. */
  tasksView: 'tasks' | 'allocation' | 'activity';
  setTasksView(v: 'tasks' | 'allocation' | 'activity'): void;
  mapSelectMode: boolean;
  composerOpen: boolean;
  devOpen: boolean;
  setDevOpen(on: boolean): void;
  /** Right panel shows System (robot stacks + RMF processes) instead of tasks. */
  systemOpen: boolean;
  setSystemOpen(on: boolean): void;
  /** Fleet control window (robot stacks via Fleet_Zenoh.sh + Open-RMF). */
  fleetDialog: boolean;
  setFleetDialog(open: boolean): void;
  /** Developer view: live terminals of every process. */
  terminalsOpen: boolean;
  setTerminalsOpen(open: boolean): void;
  devRobot: string | null;
  devTool: DevTool;
  devDrawing: boolean;
  devDraft: DevDraft | null;
  /** Manual pose estimate / Nav2 goal started from a robot card (works without the Developer panel). */
  manual: { robot: string; tool: DevTool } | null;
  startManual(robot: string, tool: DevTool): void;
  endManual(): void;
  setDevRobot(id: string): void;
  setDevTool(tool: DevTool): void;
  setDevDrawing(on: boolean): void;
  setDevDraft(d: DevDraft | null): void;
  hoverNode: string | null;
  focusedTaskId: string | null;
  layers: { labels: boolean; paths: boolean };
  /** 2026-12-14: map draws robots at their TF pose ('tf') or snapped onto the nav graph lanes/nodes ('graph'). */
  mapView: 'tf' | 'graph';
  setMapView(v: 'tf' | 'graph'): void;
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
  composeMode: 'single',
  setComposeMode: mode =>
    set(s => ({
      composeMode: mode,
      draft:
        mode === 'single'
          ? s.draft.slice(-1)
          : mode === 'demo' || mode === 'delivery' || mode === 'saved' || s.composeMode === 'delivery' || s.composeMode === 'saved'
            ? []
            : s.draft,
      mapSelectMode: mode === 'demo' || mode === 'saved' ? false : s.mapSelectMode,
    })),
  tasksView: 'tasks',
  setTasksView: v => set({ tasksView: v }),
  mapSelectMode: false,
  composerOpen: false,
  devOpen: false,
  setDevOpen: on =>
    set(on ? { devOpen: true, systemOpen: false, composerOpen: false, mapSelectMode: false, draft: [] } : { devOpen: false, devDrawing: false, devDraft: null }),
  systemOpen: false,
  fleetDialog: false,
  setFleetDialog: open => set({ fleetDialog: open }),
  terminalsOpen: false,
  setTerminalsOpen: open => set({ terminalsOpen: open }),
  setSystemOpen: on =>
    set(on ? { systemOpen: true, devOpen: false, devDrawing: false, devDraft: null, composerOpen: false, mapSelectMode: false } : { systemOpen: false }),
  devRobot: null,
  devTool: 'goal',
  devDrawing: false,
  devDraft: null,
  manual: null,
  startManual: (robot, tool) => set({ manual: { robot, tool }, devRobot: robot, devTool: tool, devDraft: null, devDrawing: true, mapSelectMode: false }),
  endManual: () => set({ manual: null, devDraft: null, devDrawing: false }),
  setDevRobot: id => set({ devRobot: id, devDraft: null, devDrawing: false }),
  setDevTool: tool => set({ devTool: tool }),
  setDevDrawing: on => set({ devDrawing: on }),
  setDevDraft: d => set({ devDraft: d }),
  hoverNode: null,
  focusedTaskId: null,
  layers: { labels: true, paths: true },
  mapView: typeof localStorage !== 'undefined' && localStorage.getItem('fms.mapView') === 'graph' ? 'graph' : 'tf',
  setMapView: v => {
    localStorage.setItem('fms.mapView', v);
    set({ mapView: v });
  },
  toggleSelected: id =>
    set(s => ({ selected: s.selected.includes(id) ? s.selected.filter(x => x !== id) : [...s.selected, id] })),
  setSelected: ids => set({ selected: ids }),
  toggleDraftNode: id =>
    set(s =>
      s.composeMode === 'single'
        ? { draft: s.draft[0] === id ? [] : [id] } // single location: picking another one replaces it
        : s.composeMode === 'delivery'
          ? // delivery: 1st pick = pick-up, 2nd = drop-off, a further pick replaces the drop-off
            { draft: s.draft.includes(id) ? s.draft.filter(x => x !== id) : s.draft.length < 2 ? [...s.draft, id] : [s.draft[0], id] }
          : { draft: s.draft.includes(id) ? s.draft.filter(x => x !== id) : [...s.draft, id] },
    ),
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
