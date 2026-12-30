// Tabler Icons (MIT, @tabler/icons 3.24.0), outline set; the inner paths of each SVG are inlined at build time.
import type { JSX } from 'preact';

const raw = import.meta.glob('../node_modules/@tabler/icons/icons/outline/{file-import,folder-open,vector-triangle,list-check,arrows-vertical,rotate-clockwise,steering-wheel,player-play,player-pause,maximize,zoom-in,zoom-out,cube,perspective,box,folder,chevron-down,chevron-right,x,arrow-back-up,arrow-forward-up,refresh,circle-x,alert-triangle,circle-check,chart-line,sun,moon,device-desktop,mouse,search,crosshair,info-circle,eye,player-stop,flag,route,road,git-compare,adjustments,video,player-skip-back,car,eye-off,ruler-measure,ruler-2,camera,scissors,layout-columns,arrows-horizontal,weight,box-multiple,player-record,photo,angle,map,navigation,device-floppy,file-export,history,report-analytics,files,file-plus,help-circle,compass,bulb,home,check,checks,arrow-left,arrow-right,pencil,switch-vertical,switch-horizontal,circle-dashed,focus-2,hand-click,tag,loader-2,flip-horizontal,tool,forms,clipboard-list,link,unlink,plus,trash,file-spreadsheet,table-import,table-plus,calculator,copy,download,flask,stopwatch,target-arrow,chart-dots,gauge,drone,minus,keyboard,bug}.svg', { query: '?raw', import: 'default', eager: true }) as Record<string, string>;

const inner: Record<string, string> = {};
for (const [path, svg] of Object.entries(raw)) {
  const name = path.split('/').pop()!.replace('.svg', '');
  inner[name] = svg.replace(/^[\s\S]*?<svg[^>]*>/, '').replace(/<\/svg>\s*$/, '').replace(/<path stroke="none" d="M0 0h24v24H0z" fill="none"\/>/, '');
}

export type IconName = keyof typeof inner | string;

export function Icon(p: { name: IconName; size?: number; stroke?: number; class?: string; style?: JSX.CSSProperties }) {
  const s = p.size ?? 16;
  return <svg class={'ic ' + (p.class ?? '')} width={s} height={s} viewBox="0 0 24 24" stroke-width={p.stroke ?? 1.7} style={p.style}
    aria-hidden="true" dangerouslySetInnerHTML={{ __html: inner[p.name] ?? '' }} />;
}

/** Point glyph: square for inboard (chassis-side) points, circle for outboard / moving ones (DESIGN.md). */
export function Glyph(p: { kind: 'inboard' | 'outboard'; color: string }) {
  return <svg class="ic" width={16} height={16} viewBox="0 0 24 24" stroke-width={1.8} style={{ stroke: p.color }} aria-hidden="true">
    {p.kind === 'inboard' ? <path d="M8 8h8v8h-8z" /> : <circle cx="12" cy="12" r="4" />}
  </svg>;
}
