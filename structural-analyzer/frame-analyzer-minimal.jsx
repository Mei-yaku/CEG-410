import React, { useState, useRef, useEffect } from 'react';

// ============================================================================
// TYPES
// ============================================================================

type SupportType = 'free' | 'pinned' | 'fixed' | 'roller';
type LoadType = 'point' | 'udl' | 'vdl';

interface Node {
  id: number;
  x: number;
  y: number;
  support: SupportType;
  theta: number;
  rx: number;
  ry: number;
  rm: number;
}

interface Member {
  id: number;
  start: number;
  end: number;
  E: number;
  I: number;
  loads: Load[];
}

interface Load {
  type: LoadType;
  mag: number;
  pos?: number;
  magEnd?: number;
}

interface MemberResults {
  L: number;
  angle: number;
  cos: number;
  sin: number;
  isVert: boolean;
  isHoriz: boolean;
  femAB: number;
  femBA: number;
  mAB: number;
  mBA: number;
  vA: number;
  vB: number;
}

// ============================================================================
// FRAME ANALYSIS ENGINE
// ============================================================================

class FrameSolver {
  nodes: Node[];
  members: Member[];
  memberResults: Map<number, MemberResults>;
  canSway: boolean;

  constructor(nodes: Node[], members: Member[], canSway: boolean) {
    this.nodes = JSON.parse(JSON.stringify(nodes));
    this.members = JSON.parse(JSON.stringify(members));
    this.memberResults = new Map();
    this.canSway = canSway;
  }

  private getMemberGeometry(m: Member) {
    const nodeA = this.nodes.find(n => n.id === m.start)!;
    const nodeB = this.nodes.find(n => n.id === m.end)!;
    const dx = nodeB.x - nodeA.x;
    const dy = nodeB.y - nodeA.y;
    const L = Math.sqrt(dx * dx + dy * dy);
    const angle = Math.atan2(dy, dx);
    const cos = Math.cos(angle);
    const sin = Math.sin(angle);
    return { nodeA, nodeB, L, angle, cos, sin, isVert: Math.abs(cos) < 0.01, isHoriz: Math.abs(sin) < 0.01 };
  }

  private calcFEM(m: Member, geom: any): [number, number] {
    let femAB = 0, femBA = 0;
    const L = geom.L;

    for (const load of m.loads) {
      if (load.type === 'point' && load.pos !== undefined) {
        const a = load.pos;
        const b = L - a;
        femAB -= (load.mag * a * b * b) / (L * L);
        femBA += (load.mag * a * a * b) / (L * L);
      } else if (load.type === 'udl') {
        femAB -= (load.mag * L * L) / 12;
        femBA += (load.mag * L * L) / 12;
      } else if (load.type === 'vdl' && load.magEnd !== undefined) {
        const w1 = load.mag;
        const w2 = load.magEnd;
        const wRect = Math.min(w1, w2);
        const wTri = Math.abs(w2 - w1);
        femAB -= (wRect * L * L) / 12;
        femBA += (wRect * L * L) / 12;
        if (w2 > w1) {
          femAB -= (wTri * L * L) / 20;
          femBA += (wTri * L * L) / 30;
        } else {
          femAB -= (wTri * L * L) / 30;
          femBA += (wTri * L * L) / 20;
        }
      }
    }
    return [femAB, femBA];
  }

  solve(): number {
    // Compute geometry and FEMs
    const geoms = new Map();
    for (const m of this.members) {
      const geom = this.getMemberGeometry(m);
      const [femAB, femBA] = this.calcFEM(m, geom);
      geoms.set(m.id, { ...geom, femAB, femBA });
    }

    // Build system
    const rotDofs = this.nodes.filter(n => n.support !== 'fixed');
    const dofMap = new Map(rotDofs.map((n, i) => [n.id, i]));
    const nDof = rotDofs.length + (this.canSway ? 1 : 0);

    if (nDof === 0) throw new Error('Fully constrained');

    const K = Array(nDof).fill(0).map(() => Array(nDof).fill(0));
    const F = Array(nDof).fill(0);

    for (const m of this.members) {
      const g = geoms.get(m.id);
      const k = 2 * m.E * m.I / g.L;
      const iA = dofMap.get(m.start);
      const iB = dofMap.get(m.end);

      if (iA !== undefined) {
        K[iA][iA] += 2 * k;
        F[iA] -= g.femAB;
        if (iB !== undefined) K[iA][iB] += k;
        if (this.canSway && g.isVert) K[iA][nDof - 1] -= 3 * k / g.L;
      }

      if (iB !== undefined) {
        K[iB][iB] += 2 * k;
        F[iB] -= g.femBA;
        if (iA !== undefined) K[iB][iA] += k;
        if (this.canSway && g.isVert) K[iB][nDof - 1] -= 3 * k / g.L;
      }
    }

    if (this.canSway) {
      for (const m of this.members) {
        const g = geoms.get(m.id);
        if (!g.isVert) continue;
        const k = 2 * m.E * m.I / g.L;
        F[nDof - 1] -= (g.femAB + g.femBA) / g.L;
        const iA = dofMap.get(m.start);
        const iB = dofMap.get(m.end);
        if (iA !== undefined) K[nDof - 1][iA] += 3 * k / g.L;
        if (iB !== undefined) K[nDof - 1][iB] += 3 * k / g.L;
        K[nDof - 1][nDof - 1] -= 6 * k / (g.L * g.L);
      }
    }

    // Solve
    const x = this.gaussElim(K, F);
    rotDofs.forEach((n, i) => n.theta = x[i]);
    const sway = this.canSway ? x[nDof - 1] : 0;

    // Member moments
    for (const m of this.members) {
      const g = geoms.get(m.id);
      const k = 2 * m.E * m.I / g.L;
      const tA = g.nodeA.theta;
      const tB = g.nodeB.theta;
      const psi = (this.canSway && g.isVert) ? sway / g.L : 0;
      const mAB = g.femAB + k * (2 * tA + tB - 3 * psi);
      const mBA = g.femBA + k * (tA + 2 * tB - 3 * psi);

      // Shear
      let totTrans = 0, momB = 0;
      for (const load of m.loads) {
        if (load.type === 'point' && load.pos !== undefined) {
          totTrans += load.mag;
          momB += load.mag * (g.L - load.pos);
        } else if (load.type === 'udl') {
          const tot = load.mag * g.L;
          totTrans += tot;
          momB += tot * g.L / 2;
        } else if (load.type === 'vdl' && load.magEnd !== undefined) {
          const avg = (load.mag + load.magEnd) / 2;
          const tot = avg * g.L;
          totTrans += tot;
          let centroid = g.L / 2;
          if (Math.abs(load.magEnd - load.mag) > 1e-6) {
            if (load.magEnd > load.mag) {
              centroid = g.L * (load.mag + 2 * load.magEnd) / (3 * (load.mag + load.magEnd));
            } else {
              centroid = g.L * (2 * load.mag + load.magEnd) / (3 * (load.mag + load.magEnd));
            }
          }
          momB += tot * (g.L - centroid);
        }
      }
      const vA = (momB - mAB - mBA) / g.L;
      const vB = -(totTrans - vA);

      this.memberResults.set(m.id, {
        L: g.L,
        angle: g.angle,
        cos: g.cos,
        sin: g.sin,
        isVert: g.isVert,
        isHoriz: g.isHoriz,
        femAB: g.femAB,
        femBA: g.femBA,
        mAB,
        mBA,
        vA,
        vB
      });
    }

    // Reactions
    for (const node of this.nodes) {
      if (node.support === 'free') continue;
      let fx = 0, fy = 0, m = 0;
      for (const mem of this.members) {
        const res = this.memberResults.get(mem.id)!;
        if (mem.start === node.id) {
          fx += res.vA * res.sin;
          fy += -res.vA * res.cos;
          m += res.mAB;
        } else if (mem.end === node.id) {
          fx += -res.vB * res.sin;
          fy += res.vB * res.cos;
          m += res.mBA;
        }
      }
      node.rx = -fx;
      node.ry = -fy;
      if (node.support === 'fixed') node.rm = -m;
    }

    return sway;
  }

  private gaussElim(A: number[][], b: number[]): number[] {
    const n = A.length;
    const aug = A.map((row, i) => [...row, b[i]]);

    for (let i = 0; i < n; i++) {
      let max = i;
      for (let k = i + 1; k < n; k++) {
        if (Math.abs(aug[k][i]) > Math.abs(aug[max][i])) max = k;
      }
      [aug[i], aug[max]] = [aug[max], aug[i]];
      if (Math.abs(aug[i][i]) < 1e-10) throw new Error('Singular matrix');
      for (let k = i + 1; k < n; k++) {
        const f = aug[k][i] / aug[i][i];
        for (let j = i; j <= n; j++) aug[k][j] -= f * aug[i][j];
      }
    }

    const x = Array(n).fill(0);
    for (let i = n - 1; i >= 0; i--) {
      x[i] = aug[i][n];
      for (let j = i + 1; j < n; j++) x[i] -= aug[i][j] * x[j];
      x[i] /= aug[i][i];
    }
    return x;
  }

  getDiagram(memId: number, type: 'bmd' | 'sfd', pts: number = 100) {
    const m = this.members.find(mm => mm.id === memId)!;
    const res = this.memberResults.get(memId)!;
    const data = [];

    for (let i = 0; i <= pts; i++) {
      const s = (res.L * i) / pts;
      let val = type === 'bmd' ? res.mAB + res.vA * s : res.vA;

      for (const load of m.loads) {
        if (load.type === 'point' && load.pos !== undefined && s >= load.pos) {
          if (type === 'bmd') val -= load.mag * (s - load.pos);
          else val -= load.mag;
        } else if (load.type === 'udl') {
          if (type === 'bmd') val -= 0.5 * load.mag * s * s;
          else val -= load.mag * s;
        } else if (load.type === 'vdl' && load.magEnd !== undefined) {
          const ws = load.mag + (load.magEnd - load.mag) * s / res.L;
          const avg = (load.mag + ws) / 2;
          if (type === 'bmd') val -= 0.5 * avg * s * s;
          else val -= avg * s;
        }
      }
      data.push({ s, val });
    }
    return data;
  }
}

// ============================================================================
// DESIGN
// ============================================================================

function designBeam(M: number, fck: number, fy: number, b: number, cover: number) {
  const bMm = b * 1000;
  const fcd = 0.67 * fck / 1.5;
  const fyd = fy / 1.15;
  const xuLim = 0.48;
  const MuLim = 0.36 * xuLim * (1 - 0.42 * xuLim) * fcd;
  const Md = Math.abs(M) * 1e6;
  const dReq = Math.sqrt(Md / (MuLim * bMm));
  let D = Math.ceil((dReq + cover + 16) / 25) * 25;
  const d = D - cover - 16;
  const MuLimAct = MuLim * bMm * d * d;
  let Ast = 0, type = '';
  if (Md <= MuLimAct) {
    Ast = 0.5 * fcd * bMm * d * (1 - Math.sqrt(1 - 4.6 * Md / (fcd * bMm * d * d))) / fyd;
    type = 'Singly';
  } else {
    Ast = 0.5 * fcd * bMm * d / fyd + (Md - MuLimAct) / (fyd * 0.9 * d);
    type = 'Doubly';
  }
  Ast = Math.max(Ast, 0.85 * bMm * d / fy);
  return { D, d, Ast, type };
}

function designColumn(P: number, M: number, fck: number, fy: number, size: number, cover: number) {
  const fcd = 0.67 * fck / 1.5;
  const fyd = fy / 1.15;
  const PuMax = 0.4 * fck * size * size / 1000;
  let Asc = P > 0.1 * PuMax 
    ? Math.max(0.008 * size * size, (P * 1000 - 0.4 * fcd * size * size) / fyd)
    : 0.008 * size * size;
  Asc = Math.max(Asc, 0.008 * size * size);
  Asc = Math.min(Asc, 0.04 * size * size);
  return { size, Asc, pct: (Asc / (size * size)) * 100, PuMax, util: PuMax > 0 ? (P / PuMax) * 100 : 0 };
}

// ============================================================================
// SVG FRAME RENDERER
// ============================================================================

interface FrameViewProps {
  nodes: Node[];
  members: Member[];
  results?: Map<number, MemberResults>;
  mode: 'structure' | 'bmd' | 'sfd';
}

const FrameView: React.FC<FrameViewProps> = ({ nodes, members, results, mode }) => {
  const svgRef = useRef<SVGSVGElement>(null);
  const [viewBox, setViewBox] = useState('0 0 800 600');

  useEffect(() => {
    if (nodes.length === 0) return;

    const xs = nodes.map(n => n.x);
    const ys = nodes.map(n => n.y);
    const minX = Math.min(...xs);
    const maxX = Math.max(...xs);
    const minY = Math.min(...ys);
    const maxY = Math.max(...ys);

    const w = maxX - minX || 10;
    const h = maxY - minY || 10;
    const pad = Math.max(w, h) * 0.2;

    setViewBox(`${minX - pad} ${minY - pad} ${w + 2 * pad} ${h + 2 * pad}`);
  }, [nodes]);

  const renderSupport = (n: Node) => {
    const size = 0.3;
    if (n.support === 'pinned') {
      return (
        <g key={`sup-${n.id}`}>
          <polygon
            points={`${n.x},${n.y} ${n.x - size},${n.y + size * 1.5} ${n.x + size},${n.y + size * 1.5}`}
            fill="#60a5fa"
            stroke="#1e40af"
            strokeWidth="0.05"
          />
          <line x1={n.x - size * 1.2} y1={n.y + size * 1.5} x2={n.x + size * 1.2} y2={n.y + size * 1.5} stroke="#1e40af" strokeWidth="0.1" />
        </g>
      );
    } else if (n.support === 'fixed') {
      return (
        <g key={`sup-${n.id}`}>
          <rect x={n.x - size} y={n.y - size} width={size * 2} height={size * 2} fill="#f59e0b" stroke="#b45309" strokeWidth="0.05" />
          {[...Array(4)].map((_, i) => (
            <line
              key={i}
              x1={n.x - size}
              y1={n.y - size + i * size / 2}
              x2={n.x + size}
              y2={n.y - size + i * size / 2}
              stroke="#78350f"
              strokeWidth="0.02"
            />
          ))}
        </g>
      );
    } else if (n.support === 'roller') {
      return (
        <g key={`sup-${n.id}`}>
          <polygon
            points={`${n.x},${n.y} ${n.x - size},${n.y + size * 1.2} ${n.x + size},${n.y + size * 1.2}`}
            fill="#10b981"
            stroke="#065f46"
            strokeWidth="0.05"
          />
          <circle cx={n.x - size * 0.5} cy={n.y + size * 1.5} r={size * 0.2} fill="white" stroke="#065f46" strokeWidth="0.03" />
          <circle cx={n.x + size * 0.5} cy={n.y + size * 1.5} r={size * 0.2} fill="white" stroke="#065f46" strokeWidth="0.03" />
        </g>
      );
    }
    return null;
  };

  const renderDiagram = () => {
    if (!results || mode === 'structure') return null;
    
    const diagrams = [];
    let maxVal = 0;

    for (const m of members) {
      const solver = new FrameSolver(nodes, members, false);
      solver.memberResults = results;
      const data = solver.getDiagram(m.id, mode);
      maxVal = Math.max(maxVal, ...data.map(d => Math.abs(d.val)));
    }

    const scale = maxVal > 0 ? 0.5 / maxVal : 0;

    for (const m of members) {
      const res = results.get(m.id);
      if (!res) continue;

      const nA = nodes.find(n => n.id === m.start)!;
      const nB = nodes.find(n => n.id === m.end)!;

      const solver = new FrameSolver(nodes, members, false);
      solver.memberResults = results;
      const data = solver.getDiagram(m.id, mode, 50);

      const points = data.map(d => {
        const ratio = d.s / res.L;
        const x = nA.x + ratio * (nB.x - nA.x);
        const y = nA.y + ratio * (nB.y - nA.y);
        const offset = d.val * scale;
        const perpX = -Math.sin(res.angle) * offset;
        const perpY = Math.cos(res.angle) * offset;
        return { x: x + perpX, y: y + perpY, origX: x, origY: y };
      });

      const pathD = points.map((p, i) => `${i === 0 ? 'M' : 'L'} ${p.x},${p.y}`).join(' ');
      const fillPath = pathD + ' ' + points.reverse().map(p => `L ${p.origX},${p.origY}`).join(' ') + ' Z';

      diagrams.push(
        <path
          key={`diag-${m.id}`}
          d={fillPath}
          fill={mode === 'bmd' ? '#f59e0b40' : '#60a5fa40'}
          stroke={mode === 'bmd' ? '#f59e0b' : '#60a5fa'}
          strokeWidth="0.04"
        />
      );
    }

    return diagrams;
  };

  return (
    <svg ref={svgRef} viewBox={viewBox} className="w-full h-full" style={{ transform: 'scaleY(-1)' }}>
      {/* Members */}
      {members.map(m => {
        const nA = nodes.find(n => n.id === m.start)!;
        const nB = nodes.find(n => n.id === m.end)!;
        return (
          <line
            key={`mem-${m.id}`}
            x1={nA.x}
            y1={nA.y}
            x2={nB.x}
            y2={nB.y}
            stroke="#94a3b8"
            strokeWidth="0.15"
            strokeLinecap="round"
          />
        );
      })}

      {/* Diagrams */}
      {renderDiagram()}

      {/* Supports */}
      {nodes.map(renderSupport)}

      {/* Nodes */}
      {nodes.map(n => (
        <circle key={`node-${n.id}`} cx={n.x} cy={n.y} r="0.15" fill="#f59e0b" stroke="#b45309" strokeWidth="0.04" />
      ))}
    </svg>
  );
};

// ============================================================================
// MAIN COMPONENT
// ============================================================================

export default function FrameAnalyzerMinimal() {
  const [E, setE] = useState(200);
  const [nodes, setNodes] = useState<Node[]>([
    { id: 0, x: 0, y: 0, support: 'fixed', theta: 0, rx: 0, ry: 0, rm: 0 },
    { id: 1, x: 0, y: 4, support: 'free', theta: 0, rx: 0, ry: 0, rm: 0 },
    { id: 2, x: 5, y: 4, support: 'free', theta: 0, rx: 0, ry: 0, rm: 0 },
    { id: 3, x: 5, y: 0, support: 'pinned', theta: 0, rx: 0, ry: 0, rm: 0 }
  ]);
  const [members, setMembers] = useState<Member[]>([
    { id: 0, start: 0, end: 1, E: 200e9, I: 1e-6, loads: [] },
    { id: 1, start: 1, end: 2, E: 200e9, I: 1e-6, loads: [{ type: 'udl', mag: 10 }] },
    { id: 2, start: 2, end: 3, E: 200e9, I: 1e-6, loads: [] }
  ]);
  const [sway, setSway] = useState(false);
  const [fck, setFck] = useState(25);
  const [fy, setFy] = useState(415);
  const [beamW, setBeamW] = useState(0.3);
  const [colSize, setColSize] = useState(300);
  const [cover, setCover] = useState(40);

  const [results, setResults] = useState<any>(null);
  const [view, setView] = useState<'structure' | 'bmd' | 'sfd'>('structure');

  const analyze = () => {
    try {
      const solver = new FrameSolver(nodes, members, sway);
      const swayDelta = solver.solve();

      const maxMB = Math.max(...solver.memberResults.values().filter((r: MemberResults) => r.isHoriz).flatMap(r => [Math.abs(r.mAB), Math.abs(r.mBA)]), 0);
      const maxMC = Math.max(...solver.memberResults.values().filter((r: MemberResults) => r.isVert).flatMap(r => [Math.abs(r.mAB), Math.abs(r.mBA)]), 0);

      const beamDes = maxMB > 0 ? designBeam(maxMB, fck, fy, beamW, cover) : null;
      const colDes = maxMC > 0 ? designColumn(0, maxMC, fck, fy, colSize, cover) : null;

      setResults({
        nodes: solver.nodes,
        memberResults: solver.memberResults,
        swayDelta,
        maxMB,
        maxMC,
        beamDes,
        colDes
      });
    } catch (e: any) {
      alert(`Error: ${e.message}`);
    }
  };

  const addNode = () => setNodes([...nodes, { id: nodes.length, x: 0, y: 0, support: 'free', theta: 0, rx: 0, ry: 0, rm: 0 }]);
  const addMember = () => {
    if (nodes.length < 2) return;
    setMembers([...members, { id: members.length, start: 0, end: 1, E: E * 1e9, I: 1e-6, loads: [] }]);
  };
  const addLoad = (mIdx: number) => {
    const newMems = [...members];
    newMems[mIdx].loads.push({ type: 'udl', mag: 10 });
    setMembers(newMems);
  };

  return (
    <div className="min-h-screen bg-gradient-to-br from-gray-50 to-gray-100 text-gray-900">
      {/* Header */}
      <header className="bg-white/80 backdrop-blur-xl border-b border-gray-200 sticky top-0 z-50 shadow-sm">
        <div className="max-w-7xl mx-auto px-6 py-4 flex items-center justify-between">
          <div>
            <h1 className="text-2xl font-light tracking-tight text-gray-900">Frame Analyzer</h1>
            <p className="text-xs text-gray-500 mt-0.5">Slope-Deflection Analysis & Design</p>
          </div>
          <button
            onClick={analyze}
            className="px-6 py-2.5 bg-blue-600 hover:bg-blue-700 text-white text-sm font-medium rounded-lg shadow-lg shadow-blue-600/20 transition-all"
          >
            Analyze
          </button>
        </div>
      </header>

      <div className="max-w-7xl mx-auto p-6 grid grid-cols-12 gap-6">
        {/* Left Sidebar */}
        <aside className="col-span-3 space-y-4">
          {/* Material */}
          <div className="bg-white/80 backdrop-blur-xl rounded-2xl p-5 shadow-sm border border-gray-200">
            <h3 className="text-sm font-semibold text-gray-700 mb-3">Material</h3>
            <div>
              <label className="text-xs text-gray-600">E (GPa)</label>
              <input
                type="number"
                value={E}
                onChange={e => setE(parseFloat(e.target.value) || 200)}
                className="w-full mt-1 px-3 py-2 bg-gray-50 border border-gray-300 rounded-lg text-sm focus:ring-2 focus:ring-blue-500 focus:border-transparent outline-none"
              />
            </div>
          </div>

          {/* Nodes */}
          <div className="bg-white/80 backdrop-blur-xl rounded-2xl p-5 shadow-sm border border-gray-200">
            <div className="flex items-center justify-between mb-3">
              <h3 className="text-sm font-semibold text-gray-700">Nodes</h3>
              <button onClick={addNode} className="px-2 py-1 bg-blue-50 text-blue-600 text-xs rounded-lg hover:bg-blue-100">
                + Add
              </button>
            </div>
            <div className="space-y-2 max-h-64 overflow-y-auto">
              {nodes.map((n, i) => (
                <div key={n.id} className="p-2 bg-gray-50 rounded-lg space-y-1.5">
                  <div className="text-xs font-medium text-gray-700">Node {n.id}</div>
                  <div className="grid grid-cols-2 gap-1.5">
                    <input
                      type="number"
                      value={n.x}
                      onChange={e => {
                        const nn = [...nodes];
                        nn[i].x = parseFloat(e.target.value) || 0;
                        setNodes(nn);
                      }}
                      placeholder="X"
                      className="px-2 py-1 bg-white border border-gray-300 rounded text-xs"
                    />
                    <input
                      type="number"
                      value={n.y}
                      onChange={e => {
                        const nn = [...nodes];
                        nn[i].y = parseFloat(e.target.value) || 0;
                        setNodes(nn);
                      }}
                      placeholder="Y"
                      className="px-2 py-1 bg-white border border-gray-300 rounded text-xs"
                    />
                  </div>
                  <select
                    value={n.support}
                    onChange={e => {
                      const nn = [...nodes];
                      nn[i].support = e.target.value as SupportType;
                      setNodes(nn);
                    }}
                    className="w-full px-2 py-1 bg-white border border-gray-300 rounded text-xs"
                  >
                    <option value="free">Free</option>
                    <option value="pinned">Pinned</option>
                    <option value="fixed">Fixed</option>
                    <option value="roller">Roller</option>
                  </select>
                </div>
              ))}
            </div>
          </div>

          {/* Members */}
          <div className="bg-white/80 backdrop-blur-xl rounded-2xl p-5 shadow-sm border border-gray-200">
            <div className="flex items-center justify-between mb-3">
              <h3 className="text-sm font-semibold text-gray-700">Members</h3>
              <button onClick={addMember} className="px-2 py-1 bg-green-50 text-green-600 text-xs rounded-lg hover:bg-green-100">
                + Add
              </button>
            </div>
            <div className="space-y-2 max-h-64 overflow-y-auto">
              {members.map((m, i) => (
                <div key={m.id} className="p-2 bg-gray-50 rounded-lg space-y-1.5">
                  <div className="text-xs font-medium text-gray-700">Member {m.id}</div>
                  <div className="grid grid-cols-2 gap-1.5">
                    <select
                      value={m.start}
                      onChange={e => {
                        const mm = [...members];
                        mm[i].start = parseInt(e.target.value);
                        setMembers(mm);
                      }}
                      className="px-2 py-1 bg-white border border-gray-300 rounded text-xs"
                    >
                      {nodes.map(n => <option key={n.id} value={n.id}>{n.id}</option>)}
                    </select>
                    <select
                      value={m.end}
                      onChange={e => {
                        const mm = [...members];
                        mm[i].end = parseInt(e.target.value);
                        setMembers(mm);
                      }}
                      className="px-2 py-1 bg-white border border-gray-300 rounded text-xs"
                    >
                      {nodes.map(n => <option key={n.id} value={n.id}>{n.id}</option>)}
                    </select>
                  </div>
                  <button
                    onClick={() => addLoad(i)}
                    className="w-full px-2 py-1 bg-amber-50 text-amber-600 text-xs rounded hover:bg-amber-100"
                  >
                    + Load
                  </button>
                  {m.loads.map((l, li) => (
                    <div key={li} className="p-1.5 bg-white rounded space-y-1">
                      <select
                        value={l.type}
                        onChange={e => {
                          const mm = [...members];
                          mm[i].loads[li].type = e.target.value as LoadType;
                          setMembers(mm);
                        }}
                        className="w-full px-2 py-1 bg-gray-50 border border-gray-300 rounded text-xs"
                      >
                        <option value="point">Point</option>
                        <option value="udl">UDL</option>
                        <option value="vdl">VDL</option>
                      </select>
                      <input
                        type="number"
                        value={l.mag}
                        onChange={e => {
                          const mm = [...members];
                          mm[i].loads[li].mag = parseFloat(e.target.value) || 0;
                          setMembers(mm);
                        }}
                        placeholder="Mag"
                        className="w-full px-2 py-1 bg-gray-50 border border-gray-300 rounded text-xs"
                      />
                      {l.type === 'point' && (
                        <input
                          type="number"
                          value={l.pos || 0}
                          onChange={e => {
                            const mm = [...members];
                            mm[i].loads[li].pos = parseFloat(e.target.value) || 0;
                            setMembers(mm);
                          }}
                          placeholder="Position"
                          className="w-full px-2 py-1 bg-gray-50 border border-gray-300 rounded text-xs"
                        />
                      )}
                      {l.type === 'vdl' && (
                        <input
                          type="number"
                          value={l.magEnd || 0}
                          onChange={e => {
                            const mm = [...members];
                            mm[i].loads[li].magEnd = parseFloat(e.target.value) || 0;
                            setMembers(mm);
                          }}
                          placeholder="End Mag"
                          className="w-full px-2 py-1 bg-gray-50 border border-gray-300 rounded text-xs"
                        />
                      )}
                    </div>
                  ))}
                </div>
              ))}
            </div>
          </div>

          {/* Options */}
          <div className="bg-white/80 backdrop-blur-xl rounded-2xl p-5 shadow-sm border border-gray-200">
            <h3 className="text-sm font-semibold text-gray-700 mb-3">Options</h3>
            <label className="flex items-center gap-2">
              <input type="checkbox" checked={sway} onChange={e => setSway(e.target.checked)} className="rounded" />
              <span className="text-sm text-gray-600">Allow Sway</span>
            </label>
          </div>

          {/* Design */}
          <div className="bg-white/80 backdrop-blur-xl rounded-2xl p-5 shadow-sm border border-gray-200">
            <h3 className="text-sm font-semibold text-gray-700 mb-3">Design</h3>
            <div className="space-y-2">
              <div>
                <label className="text-xs text-gray-600">fck (MPa)</label>
                <input
                  type="number"
                  value={fck}
                  onChange={e => setFck(parseFloat(e.target.value) || 25)}
                  className="w-full mt-1 px-2 py-1 bg-gray-50 border border-gray-300 rounded text-xs"
                />
              </div>
              <div>
                <label className="text-xs text-gray-600">fy (MPa)</label>
                <input
                  type="number"
                  value={fy}
                  onChange={e => setFy(parseFloat(e.target.value) || 415)}
                  className="w-full mt-1 px-2 py-1 bg-gray-50 border border-gray-300 rounded text-xs"
                />
              </div>
            </div>
          </div>
        </aside>

        {/* Main Content */}
        <main className="col-span-9 space-y-6">
          {/* View Selector */}
          <div className="flex gap-2">
            {(['structure', 'bmd', 'sfd'] as const).map(v => (
              <button
                key={v}
                onClick={() => setView(v)}
                className={`px-4 py-2 text-sm font-medium rounded-lg transition-all ${
                  view === v
                    ? 'bg-blue-600 text-white shadow-lg shadow-blue-600/30'
                    : 'bg-white text-gray-600 hover:bg-gray-50'
                }`}
              >
                {v.toUpperCase()}
              </button>
            ))}
          </div>

          {/* Frame View */}
          <div className="bg-white/80 backdrop-blur-xl rounded-2xl p-6 shadow-sm border border-gray-200" style={{ height: '500px' }}>
            <FrameView nodes={nodes} members={members} results={results?.memberResults} mode={view} />
          </div>

          {/* Results */}
          {results && (
            <>
              <div className="grid grid-cols-4 gap-4">
                <div className="bg-gradient-to-br from-blue-50 to-blue-100/50 rounded-2xl p-4 border border-blue-200">
                  <div className="text-xs text-blue-700 mb-1">Max Beam Moment</div>
                  <div className="text-2xl font-bold text-blue-900">{results.maxMB.toFixed(2)}</div>
                  <div className="text-xs text-blue-600">kN·m</div>
                </div>
                <div className="bg-gradient-to-br from-green-50 to-green-100/50 rounded-2xl p-4 border border-green-200">
                  <div className="text-xs text-green-700 mb-1">Max Column Moment</div>
                  <div className="text-2xl font-bold text-green-900">{results.maxMC.toFixed(2)}</div>
                  <div className="text-xs text-green-600">kN·m</div>
                </div>
                <div className="bg-gradient-to-br from-purple-50 to-purple-100/50 rounded-2xl p-4 border border-purple-200">
                  <div className="text-xs text-purple-700 mb-1">Sway</div>
                  <div className="text-2xl font-bold text-purple-900">{(results.swayDelta * 1000).toFixed(2)}</div>
                  <div className="text-xs text-purple-600">mm</div>
                </div>
                <div className="bg-gradient-to-br from-amber-50 to-amber-100/50 rounded-2xl p-4 border border-amber-200">
                  <div className="text-xs text-amber-700 mb-1">Status</div>
                  <div className="text-lg font-bold text-amber-900">✓ Complete</div>
                </div>
              </div>

              {/* Design Results */}
              <div className="grid grid-cols-2 gap-6">
                {results.beamDes && (
                  <div className="bg-white/80 backdrop-blur-xl rounded-2xl p-6 shadow-sm border border-gray-200">
                    <h3 className="text-sm font-semibold text-gray-700 mb-4">Beam Design</h3>
                    <div className="space-y-3 text-sm">
                      <div className="flex justify-between">
                        <span className="text-gray-600">Depth:</span>
                        <span className="font-semibold">{results.beamDes.D} mm</span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-gray-600">Steel Area:</span>
                        <span className="font-semibold">{results.beamDes.Ast.toFixed(0)} mm²</span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-gray-600">Type:</span>
                        <span className="font-semibold text-blue-600">{results.beamDes.type}</span>
                      </div>
                    </div>
                  </div>
                )}
                {results.colDes && (
                  <div className="bg-white/80 backdrop-blur-xl rounded-2xl p-6 shadow-sm border border-gray-200">
                    <h3 className="text-sm font-semibold text-gray-700 mb-4">Column Design</h3>
                    <div className="space-y-3 text-sm">
                      <div className="flex justify-between">
                        <span className="text-gray-600">Size:</span>
                        <span className="font-semibold">{results.colDes.size} mm</span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-gray-600">Steel %:</span>
                        <span className="font-semibold">{results.colDes.pct.toFixed(2)}%</span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-gray-600">Utilization:</span>
                        <span className="font-semibold text-green-600">{results.colDes.util.toFixed(1)}%</span>
                      </div>
                    </div>
                  </div>
                )}
              </div>

              {/* Member Results */}
              <div className="bg-white/80 backdrop-blur-xl rounded-2xl p-6 shadow-sm border border-gray-200">
                <h3 className="text-sm font-semibold text-gray-700 mb-4">Member Forces</h3>
                <div className="overflow-x-auto">
                  <table className="w-full text-sm">
                    <thead className="border-b border-gray-200">
                      <tr>
                        <th className="px-3 py-2 text-left text-gray-600">Member</th>
                        <th className="px-3 py-2 text-right text-gray-600">M_AB</th>
                        <th className="px-3 py-2 text-right text-gray-600">M_BA</th>
                        <th className="px-3 py-2 text-right text-gray-600">V_A</th>
                        <th className="px-3 py-2 text-right text-gray-600">V_B</th>
                      </tr>
                    </thead>
                    <tbody>
                      {Array.from(results.memberResults.entries()).map(([id, res]: [number, MemberResults]) => (
                        <tr key={id} className="border-b border-gray-100">
                          <td className="px-3 py-2 text-gray-700">{id}</td>
                          <td className="px-3 py-2 text-right font-mono">{res.mAB.toFixed(3)}</td>
                          <td className="px-3 py-2 text-right font-mono">{res.mBA.toFixed(3)}</td>
                          <td className="px-3 py-2 text-right font-mono">{res.vA.toFixed(3)}</td>
                          <td className="px-3 py-2 text-right font-mono">{res.vB.toFixed(3)}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
              </div>
            </>
          )}
        </main>
      </div>
    </div>
  );
}
