// React bindings: a hook for the connection and its state, and the AR view component.

import { useEffect, useMemo, useRef, useSyncExternalStore, type CSSProperties, type ReactNode } from 'react'
import { ExtArClient, arUrl, type ExtArSnapshot } from './client'
import { ArRenderer, type ArStats, type Guidance } from './renderer'
import type { GuideOptions } from './overlay'

/**
 * Connects to the backend's /ar stream while mounted.
 * `url`: the backend (http://host:10000 or ws://host:10000/ar); default: this page's host, port 10000.
 */
export function useExtAr(url?: string): { client: ExtArClient; snapshot: ExtArSnapshot } {
  const resolved = arUrl(url)
  const client = useMemo(() => new ExtArClient(resolved), [resolved])
  useEffect(() => {
    client.connect()
    return () => client.close()
  }, [client])
  const snapshot = useSyncExternalStore(client.subscribe, client.getSnapshot)
  return { client, snapshot }
}

export interface ArViewProps {
  client: ExtArClient
  /** m, the camera above the ground */
  cameraHeight?: number
  showPoints?: boolean
  showLines?: boolean
  onGuidance?: (g: Guidance) => void
  onStats?: (s: ArStats) => void
  /** what the line guidance measures; read when the view is created */
  guide?: GuideOptions
  /** access to the renderer (recenter, the Three.js scene to add your own content) */
  onReady?: (r: ArRenderer | null) => void
  className?: string
  style?: CSSProperties
  /** overlays drawn on top of the view (HUD, crosshair, ...) */
  children?: ReactNode
}

/** The camera video with the layers drawn on it. Fills its parent; letterboxed to the video's aspect. */
export function ArView({ client, cameraHeight = 1.0, showPoints = true, showLines = true, onGuidance, onStats,
  onReady, guide, className, style, children }: ArViewProps) {
  const ref = useRef<HTMLDivElement>(null)
  const renderer = useRef<ArRenderer | null>(null)
  // callbacks through refs, so a new function on every render doesn't rebuild the renderer
  const cbs = useRef({ onGuidance, onStats, onReady })
  cbs.current = { onGuidance, onStats, onReady }

  useEffect(() => {
    const r = new ArRenderer(ref.current!, client, {
      cameraHeight,
      guide,
      onGuidance: (g) => cbs.current.onGuidance?.(g),
      onStats: (s) => cbs.current.onStats?.(s),
    })
    renderer.current = r
    cbs.current.onReady?.(r)
    return () => {
      cbs.current.onReady?.(null)
      r.dispose()
      renderer.current = null
    }
    // cameraHeight is applied below without rebuilding
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [client])

  useEffect(() => renderer.current?.setCameraHeight(cameraHeight), [cameraHeight])
  useEffect(() => renderer.current?.setVisible({ points: showPoints, lines: showLines }), [showPoints, showLines])

  return (
    <div ref={ref} className={className} style={{ overflow: 'hidden', background: '#000', ...style }}>
      {children}
    </div>
  )
}
