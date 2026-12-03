import { readFile } from 'node:fs/promises';
import { beforeAll, describe, expect, it } from 'vitest';
import { initialize, Navigator, Router, type GraphData, type RouteRequest } from './index.js';

const graph: GraphData = {
  format: 'wayfind-graph/2', nodes: [[0, 0, 0, 0], [0.001, 0, 0, 0], [0.001, 0.001, 0, 0]],
  edges: [[0, 1, 111, 3, 0, 'path'], [1, 2, 111, 3, 1, 'path']], shapes: [[], []],
  names: ['甲路', '乙路'], flags: { walk: 1, bike: 2, steps: 4, connector: 8 },
  targets: { start: [0], end: [2] },
};
const request: RouteRequest = { origin: { type: 'target', id: 'start' }, destination: { type: 'target', id: 'end' } };
beforeAll(async () => {
  const bytes = await readFile(new URL('../wasm/wayfind_wasm_bg.wasm', import.meta.url));
  await Promise.all([initialize(bytes), initialize(bytes)]);
});

describe('real WASM typed API', () => {
  it('rejects a parallel-road U-turn alternative and returns fewer routes', () => {
    const router = new Router({ ...graph,
      nodes: [[-200, 0], [-5, 0], [-5, -45], [5, -45], [5, 0], [200, 0]]
        .map(([x, y]) => [x / 111195.0802335329, y / 111195.0802335329, 0, 0] as GraphData['nodes'][number]),
      edges: [[0, 5, 400, 3, -1, 'path'], [0, 1, 195, 3, -1, 'path'], [1, 2, 45, 3, -1, 'path'],
        [2, 3, 10, 3, -1, 'path'], [3, 4, 45, 3, -1, 'path'], [4, 5, 195, 3, -1, 'path']],
      shapes: [[], [], [], [], [], []], targets: { start: [0], end: [5] },
    });
    try {
      const { routes } = router.route({ ...request, alternatives: 3 });
      expect(routes).toHaveLength(1);
      expect(routes[0].distance_m).toBe(400);
    } finally { router.free(); }
  });

  it('keeps three locally optimal alternatives on a grid', () => {
    const nodes: GraphData['nodes'] = [];
    const edges: GraphData['edges'] = [];
    for (let y = 0; y < 5; y++) {
      for (let x = 0; x < 5; x++) {
        const n = y * 5 + x;
        nodes.push([x * 100 / 111195.0802335329, y * 100 / 111195.0802335329, 0, 0]);
        if (x < 4) edges.push([n, n + 1, 100, 3, -1, 'path']);
        if (y < 4) edges.push([n, n + 5, 100, 3, -1, 'path']);
      }
    }
    const router = new Router({ ...graph, nodes, edges, shapes: edges.map(() => []),
      targets: { start: [0], end: [24] } });
    try {
      const { routes } = router.route({ ...request, alternatives: 3 });
      expect(routes).toHaveLength(3);
      expect(routes.map(r => r.distance_m)).toEqual([800, 800, 800]);
    } finally { router.free(); }
  });

  it('routes, returns shaped geometry and core Chinese instructions', () => {
    const router = new Router(graph);
    try {
      const route = router.route(request).routes[0];
      expect(route.distance_m).toBe(222);
      expect(route.duration_s).toBeCloseTo(177.6);
      expect(route.geometry).toEqual(graph.nodes.map(([lon, lat]) => [lon, lat]));
      expect(route.maneuvers.map(m => m.type)).toEqual(['depart', 'arrive']);
      expect(route.maneuvers[0].instruction).toContain('222 米');
      expect(route.maneuvers[0].choice).toBeUndefined();
      const nav = new Navigator(route);
      try {
        expect(nav.update(0, 0, 0, 5, null, 0).voice_prompts[0].stage).toBe('depart');
        expect(nav.update(0.001, 0.001, 0, 5, undefined, 180_000).arrived).toBe(true);
        expect(nav.update(0.001, 0.001, 0, 5, 0, 181_000).voice_prompts).toEqual([]);
      } finally { nav.free(); }
    } finally { router.free(); }
  });

  it('retains lift landings and requires the same floor for room arrival', () => {
    const router = new Router({
      ...graph,
      nodes: [[0, 0, -1, -3, 'hall'], [0.0001, 0, -1, -3, 'hall'],
        [0.0001, 0, 1, 0, 'hall'], [0.0002, 0, 1, 0, 'hall'], [0.0002, 0, 1, 0, 'hall']],
      edges: [[0, 1, 11, 1, -1, 'path'], [1, 2, 3, 1, -1, 'lift'],
        [2, 3, 11, 1, -1, 'path'], [3, 4, 0, 1, -1, 'door']],
      shapes: [[], [], [], []], targets: { '阅览室': [4] }, room_targets: ['阅览室'],
    });
    try {
      const route = router.route({ origin: { position: [0.00005, 0], level: -1 },
        destination: { type: 'target', id: '阅览室' }, avoid_steps: true }).routes[0];
      expect(route.segments.find(s => s.kind === 'lift')).toMatchObject({
        from_level: -1, to_level: 1, duration_s: 27.5,
      });
      expect(route.path.at(-1)).toEqual({ position: [0.0002, 0], level: 1, heightM: 0, building: 'hall' });
      expect(route.maneuvers.find(m => m.type === 'lift')?.instruction).toContain('电梯');
      const nav = new Navigator(route);
      try {
        expect(() => nav.update(0.00005, 0, -1.5, 1, null, 0)).toThrow();
        expect(nav.update(0.00005, 0, -1, 1, null, 0).matched_level).toBe(-1);
        expect(nav.update(0.0002, 0, -1, 1, null, 30_000).arrived).toBe(false);
        const atDoor = nav.update(0.0002, 0, 1, 1, null, 60_000);
        expect(atDoor.arrived).toBe(false);
        expect(atDoor.voice_prompts.some(v => v.text.includes('穿过门'))).toBe(true);
        expect(nav.update(0.0002, 0, 1, 1, null, 61_000).arrived).toBe(true);
      } finally { nav.free(); }
    } finally { router.free(); }
  });

  it('propagates graph, request, snapping and navigation errors as exceptions', () => {
    expect(() => new Router('{}')).toThrow();
    expect(() => new Router(JSON.stringify({ ...graph, format: 'wayfind-graph/1' }))).toThrow();
    expect(() => new Router({ ...graph, landmarks: [{ name: '', at: [0, 0] }] })).toThrow();
    expect(() => new Router({ ...graph, landmarks: [{ name: '甲广场', at: [0, 91] }] })).toThrow();
    const router = new Router(graph);
    try {
      expect(() => router.route({ ...request, destination: { type: 'target', id: 'missing' } })).toThrow();
      expect(() => router.route({ ...request, origin: { type: 'position', level: 0, position: [1, 1] } })).toThrow();
      const nav = new Navigator(router.route(request).routes[0]);
      try { expect(() => nav.update(NaN, 0, 0, 5, null, 0)).toThrow(); }
      finally { nav.free(); }
      expect(() => new Navigator('{}')).toThrow();
    } finally { router.free(); }
  });

  it('round-trips chosen branch, live landmark semantics and target names through WASM', () => {
    const router = new Router({ ...graph,
      nodes: [...graph.nodes, [0.002, 0, 0, 0]],
      edges: [...graph.edges, [1, 3, 111, 3, 0, 'path']],
      shapes: [...graph.shapes, []],
      landmarks: [{ name: '甲广场', at: [0.001, -0.0001] }],
    });
    try {
      const route = router.route(request).routes[0];
      expect(route.maneuvers[0].instruction).toContain('从start出发');
      const choice = route.maneuvers[1];
      expect(choice.choice).toMatchObject({reference:'approach', ordinal:1, count:2, forward:false});
      expect(choice.landmark).toEqual({ name: '甲广场', at: [0.001, -0.0001], relation: 'north' });
      expect(choice.instruction).toContain('在甲广场北侧，从左数第1条支路');
      const nav = new Navigator(route);
      try {
        expect(nav.update(0, 0, 0, 1, null, 0).voice_prompts[0].stage).toBe('depart');
        const advance = nav.update(0.00094, 0, 0, 1, null, 82_000).voice_prompts;
        expect(advance).toHaveLength(1);
        expect(advance[0].text).toContain(choice.instruction);
        expect(nav.update(0.001, 0, 0, 1, null, 92_000).voice_prompts).toEqual([]);
        expect(nav.update(0.001, 0.001, 0, 1, null, 200_000).voice_prompts[0].text)
          .toBe('已到达end附近，入口在您的前方');
      } finally { nav.free(); }
    } finally { router.free(); }
  });

  it('uses position projections, supports bike mode and ignores graph extensions', () => {
    const router = new Router(JSON.stringify({ ...graph, extension: { version: 10 } }));
    try {
      const route = router.route({ origin: { type: 'position', level: 0, position: [0.0002, 0.00005] },
        destination: { type: 'position', level: 0, position: [0.0008, 0.00005] }, mode: 'bike', alternatives: 3 }).routes[0];
      expect(route.distance_m).toBeCloseTo(77.72, 1);
      expect(route.geometry).toHaveLength(4);
      expect(route.duration_s).toBeLessThan(route.distance_m / 1.25);
      expect(route.maneuvers.at(-1)?.modifier).toBe('left');
    } finally { router.free(); }
  });
});

describe('v0.4.1 graph/2 and mixed-mode wire', () => {
  it('keeps stable target IDs, localizes text, and plans bike outside then walk to the room', () => {
    const source: GraphData = {
      ...graph,
      nodes: [[0,0,0,0],[0.001,0,0,0],[0.001,0,1,0,'hall'],[0.0011,0,1,0,'hall']],
      edges: [[0,1,111,3,0,'path'],[1,2,0,1,-1,'door'],[2,3,11,1,-1,'path']],
      shapes: [[],[],[]], targets: {gate:[0],hall:[1],room:[3]}, room_targets:['room'],
      labels: {gate:'甲门',hall:'甲楼',room:'乙室'},
    };
    const router = new Router(source);
    const opts: RouteRequest = {mode:'bike', origin:{type:'target',id:'gate'},destination:{type:'target',id:'room'},alternatives:3};
    try {
      const {routes} = router.route(opts);
      expect(routes).toHaveLength(1);
      const route = routes[0];
      expect(route.mode_change).toMatchObject({from:'bike',to:'walk',building:'hall',walk_to_entrance_m:0});
      expect(route.segments.map(s=>s.mode)).toEqual(['bike','walk','walk']);
      expect(route.maneuvers.find(m=>m.type==='mode_change')?.instruction).toBe('在甲楼门口停车，步行进入');
      expect(route.maneuvers[0]).toMatchObject({target_id:'gate',target_label:'甲门'});
      expect(route.maneuvers.at(-1)).toMatchObject({target_id:'room',target_label:'乙室'});
      const nav = new Navigator(route);
      try {
        expect(nav.update(0,0,0,1,null,0).active_mode).toBe('bike');
        expect(nav.update(0.001,0,0,1,null,30_000).active_mode).toBe('walk');
        expect(nav.update(0.0011,0,0,1,null,40_000).arrived).toBe(false);
        expect(nav.update(0.0011,0,1,1,null,50_000).arrived).toBe(true);
      } finally { nav.free(); }
      const back = router.route({...opts, origin:opts.destination,destination:opts.origin}).routes[0];
      expect(back.mode).toBe('walk');
      expect(back.mode_change).toBeUndefined();
      const old = new Router({...source,labels:undefined});
      try { expect(old.route(opts).routes[0].maneuvers[0].instruction).toContain('从gate出发'); }
      finally { old.free(); }
    } finally { router.free(); }
  });
});
