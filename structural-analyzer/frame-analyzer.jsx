import React, { useState, useRef, useEffect } from 'react';
import { LineChart, Line, AreaChart, Area, XAxis, YAxis, CartesianGrid, Tooltip, ResponsiveContainer } from 'recharts';

// ============================================================================
// TYPE DEFINITIONS
// ============================================================================

interface NodeType {
  id: number;
  x: number;
  y: number;
  supportType: 'free' | 'pinned' | 'fixed' | 'roller';
  theta: number;
  reactionX: number;
  reactionY: number;
  reactionM: number;
}

interface MemberType {
  nodeA: NodeType;
  nodeB: NodeType;
  E: number;
  I: number;
  EI: number;
  length: number;
  angle: number;
  cosA: number;
  sinA: number;
  isVertical: boolean;
  isHorizontal: boolean;
  loads: LoadType[];
  femAB: number;
  femBA: number;
  momentAB: number;
  momentBA: number;
  shearA: number;
  shearB: number;
  axialA: number;
  axialB: number;
}

interface LoadType {
  type: 'point' | 'udl' | 'vdl';
  magnitude: number;
  position?: number;
  magnitudeEnd?: number;
}

interface DesignParams {
  fck: number;
  fy: number;
  beamWidth: number;
  columnSize: number;
  cover: number;
}

// ============================================================================
// STRUCTURAL ANALYSIS ENGINE
// ============================================================================

class FrameAnalyzer {
  private nodes: NodeType[];
  private members: MemberType[];
  private canSway: boolean;

  constructor(nodes: NodeType[], members: MemberType[], canSway: boolean = false) {
    this.nodes = nodes;
    this.members = members;
    this.canSway = canSway;
  }

  private calculateFEMs(member: MemberType): void {
    let femAB = 0, femBA = 0;
    const L = member.length;

    for (const load of member.loads) {
      if (load.type === 'point' && load.position !== undefined) {
        const a = load.position;
        const b = L - a;
        const P = load.magnitude;
        femAB -= (P * a * b * b) / (L * L);
        femBA += (P * a * a * b) / (L * L);
      } else if (load.type === 'udl') {
        const w = load.magnitude;
        femAB -= (w * L * L) / 12;
        femBA += (w * L * L) / 12;
      } else if (load.type === 'vdl' && load.magnitudeEnd !== undefined) {
        const w1 = load.magnitude;
        const w2 = load.magnitudeEnd;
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

    member.femAB = femAB;
    member.femBA = femBA;
  }

  private solveLinearSystem(A: number[][], b: number[]): number[] {
    const n = A.length;
    const augmented = A.map((row, i) => [...row, b[i]]);

    for (let i = 0; i < n; i++) {
      let maxRow = i;
      for (let k = i + 1; k < n; k++) {
        if (Math.abs(augmented[k][i]) > Math.abs(augmented[maxRow][i])) {
          maxRow = k;
        }
      }
      [augmented[i], augmented[maxRow]] = [augmented[maxRow], augmented[i]];

      if (Math.abs(augmented[i][i]) < 1e-10) {
        throw new Error('Singular matrix - structure is unstable');
      }

      for (let k = i + 1; k < n; k++) {
        const factor = augmented[k][i] / augmented[i][i];
        for (let j = i; j < n + 1; j++) {
          augmented[k][j] -= factor * augmented[i][j];
        }
      }
    }

    const x = Array(n).fill(0);
    for (let i = n - 1; i >= 0; i--) {
      x[i] = augmented[i][n];
      for (let j = i + 1; j < n; j++) {
        x[i] -= augmented[i][j] * x[j];
      }
      x[i] /= augmented[i][i];
    }

    return x;
  }

  solve(): number {
    // Calculate FEMs
    for (const member of this.members) {
      this.calculateFEMs(member);
    }

    // Identify DOFs
    const rotationDofs = this.nodes.filter(n => n.supportType !== 'fixed');
    const dofMap = new Map(rotationDofs.map((node, idx) => [node.id, idx]));
    const nDofs = rotationDofs.length + (this.canSway ? 1 : 0);

    if (nDofs === 0) return 0;

    // Build stiffness matrix
    const K = Array(nDofs).fill(0).map(() => Array(nDofs).fill(0));
    const F = Array(nDofs).fill(0);

    for (const member of this.members) {
      const k = 2 * member.EI / member.length;

      // Node A
      if (dofMap.has(member.nodeA.id)) {
        const i = dofMap.get(member.nodeA.id)!;
        K[i][i] += 2 * k;
        F[i] -= member.femAB;

        if (dofMap.has(member.nodeB.id)) {
          const j = dofMap.get(member.nodeB.id)!;
          K[i][j] += k;
        }

        if (this.canSway && member.isVertical) {
          K[i][nDofs - 1] -= 3 * k / member.length;
        }
      }

      // Node B
      if (dofMap.has(member.nodeB.id)) {
        const i = dofMap.get(member.nodeB.id)!;
        K[i][i] += 2 * k;
        F[i] -= member.femBA;

        if (dofMap.has(member.nodeA.id)) {
          const j = dofMap.get(member.nodeA.id)!;
          K[i][j] += k;
        }

        if (this.canSway && member.isVertical) {
          K[i][nDofs - 1] -= 3 * k / member.length;
        }
      }
    }

    // Sway equilibrium
    if (this.canSway) {
      for (const member of this.members) {
        if (member.isVertical) {
          const k = 2 * member.EI / member.length;
          F[nDofs - 1] -= (member.femAB + member.femBA) / member.length;

          if (dofMap.has(member.nodeA.id)) {
            const i = dofMap.get(member.nodeA.id)!;
            K[nDofs - 1][i] += 3 * k / member.length;
          }

          if (dofMap.has(member.nodeB.id)) {
            const i = dofMap.get(member.nodeB.id)!;
            K[nDofs - 1][i] += 3 * k / member.length;
          }

          K[nDofs - 1][nDofs - 1] -= 6 * k / (member.length * member.length);
        }
      }
    }

    // Solve
    const solution = this.solveLinearSystem(K, F);

    // Extract results
    rotationDofs.forEach((node, i) => {
      node.theta = solution[i];
    });

    const swayDelta = this.canSway ? solution[nDofs - 1] : 0;

    // Calculate member end moments
    for (const member of this.members) {
      const k = 2 * member.EI / member.length;
      const thetaA = member.nodeA.theta;
      const thetaB = member.nodeB.theta;
      const psi = (this.canSway && member.isVertical) ? swayDelta / member.length : 0;

      member.momentAB = member.femAB + k * (2 * thetaA + thetaB - 3 * psi);
      member.momentBA = member.femBA + k * (thetaA + 2 * thetaB - 3 * psi);
    }

    // Calculate shear forces
    for (const member of this.members) {
      let totalTransverse = 0;
      let momentAboutB = 0;

      for (const load of member.loads) {
        if (load.type === 'point' && load.position !== undefined) {
          const a = load.position;
          const P = load.magnitude;
          totalTransverse += P;
          momentAboutB += P * (member.length - a);
        } else if (load.type === 'udl') {
          const w = load.magnitude;
          const totalLoad = w * member.length;
          totalTransverse += totalLoad;
          momentAboutB += totalLoad * member.length / 2;
        } else if (load.type === 'vdl' && load.magnitudeEnd !== undefined) {
          const w1 = load.magnitude;
          const w2 = load.magnitudeEnd;
          const wAvg = (w1 + w2) / 2;
          const totalLoad = wAvg * member.length;
          totalTransverse += totalLoad;

          let centroid;
          if (Math.abs(w2 - w1) < 1e-6) {
            centroid = member.length / 2;
          } else if (w2 > w1) {
            centroid = member.length * (w1 + 2 * w2) / (3 * (w1 + w2));
          } else {
            centroid = member.length * (2 * w1 + w2) / (3 * (w1 + w2));
          }
          momentAboutB += totalLoad * (member.length - centroid);
        }
      }

      member.shearA = (momentAboutB - member.momentAB - member.momentBA) / member.length;
      member.shearB = -(totalTransverse - member.shearA);
      member.axialA = 0;
      member.axialB = 0;
    }

    // Calculate reactions
    this.calculateReactions();

    return swayDelta;
  }

  private calculateReactions(): void {
    for (const node of this.nodes) {
      node.reactionX = 0;
      node.reactionY = 0;
      node.reactionM = 0;
    }

    for (const node of this.nodes) {
      let fx = 0, fy = 0, m = 0;

      for (const member of this.members) {
        if (member.nodeA === node) {
          fx += -member.axialA * member.cosA + member.shearA * member.sinA;
          fy += -member.axialA * member.sinA - member.shearA * member.cosA;
          m += member.momentAB;
        } else if (member.nodeB === node) {
          fx += member.axialB * member.cosA - member.shearB * member.sinA;
          fy += member.axialB * member.sinA + member.shearB * member.cosA;
          m += member.momentBA;
        }
      }

      if (node.supportType !== 'free') {
        node.reactionX = -fx;
        node.reactionY = -fy;
        if (node.supportType === 'fixed') {
          node.reactionM = -m;
        }
      }
    }
  }

  getDiagramData(member: MemberType, type: 'bmd' | 'sfd', numPoints: number = 100): { s: number; value: number }[] {
    const data: { s: number; value: number }[] = [];

    for (let i = 0; i <= numPoints; i++) {
      const s = (member.length * i) / numPoints;
      let value = 0;

      if (type === 'bmd') {
        value = member.momentAB + member.shearA * s;
        for (const load of member.loads) {
          if (load.type === 'point' && load.position !== undefined && s >= load.position) {
            value -= load.magnitude * (s - load.position);
          } else if (load.type === 'udl') {
            value -= 0.5 * load.magnitude * s * s;
          } else if (load.type === 'vdl' && load.magnitudeEnd !== undefined) {
            const w1 = load.magnitude;
            const w2 = load.magnitudeEnd;
            const ws = w1 + (w2 - w1) * s / member.length;
            const wAvg = (w1 + ws) / 2;
            value -= 0.5 * wAvg * s * s;
          }
        }
      } else {
        value = member.shearA;
        for (const load of member.loads) {
          if (load.type === 'point' && load.position !== undefined && s >= load.position) {
            value -= load.magnitude;
          } else if (load.type === 'udl') {
            value -= load.magnitude * s;
          } else if (load.type === 'vdl' && load.magnitudeEnd !== undefined) {
            const w1 = load.magnitude;
            const w2 = load.magnitudeEnd;
            const ws = w1 + (w2 - w1) * s / member.length;
            const wAvg = (w1 + ws) / 2;
            value -= wAvg * s;
          }
        }
      }

      data.push({ s, value });
    }

    return data;
  }
}

// ============================================================================
// DESIGN FUNCTIONS
// ============================================================================

function designBeam(maxMoment: number, params: DesignParams) {
  const fck = params.fck;
  const fy = params.fy;
  const b = params.beamWidth * 1000;
  const cover = params.cover;

  const fcd = 0.67 * fck / 1.5;
  const fyd = fy / 1.15;

  const xuLim = 0.48;
  const MuLim = 0.36 * xuLim * (1 - 0.42 * xuLim) * fcd;

  const Mdesign = Math.abs(maxMoment) * 1e6;
  const dReq = Math.sqrt(Mdesign / (MuLim * b));

  let D = Math.ceil((dReq + cover + 16) / 25) * 25;
  const d = D - cover - 16;

  const MuLimActual = MuLim * b * d * d;

  let Ast, sectionType;
  if (Mdesign <= MuLimActual) {
    Ast = 0.5 * fcd * b * d * (1 - Math.sqrt(1 - 4.6 * Mdesign / (fcd * b * d * d))) / fyd;
    sectionType = "Singly Reinforced";
  } else {
    Ast = 0.5 * fcd * b * d / fyd + (Mdesign - MuLimActual) / (fyd * 0.9 * d);
    sectionType = "Doubly Reinforced";
  }

  Ast = Math.max(Ast, 0.85 * b * d / fy);

  return {
    depth: D,
    effDepth: d,
    steelArea: Ast,
    sectionType
  };
}

function designColumn(axial: number, moment: number, params: DesignParams) {
  const fck = params.fck;
  const fy = params.fy;
  const size = params.columnSize;
  const cover = params.cover;

  const fcd = 0.67 * fck / 1.5;
  const fyd = fy / 1.15;

  const d = size - cover - 10;
  const eMin = Math.max(size / 500 + size / 30, 20);
  const e = Math.max(axial > 0 ? Math.abs(moment * 1e6 / axial) : 0, eMin);

  const PuMax = 0.4 * fck * size * size / 1000;

  let Asc;
  if (axial > 0.1 * PuMax) {
    Asc = Math.max(0.008 * size * size, (axial * 1000 - 0.4 * fcd * size * size) / fyd);
  } else {
    Asc = 0.008 * size * size;
  }

  Asc = Math.max(Asc, 0.008 * size * size);
  Asc = Math.min(Asc, 0.04 * size * size);

  return {
    size,
    steelArea: Asc,
    steelPercentage: (Asc / (size * size)) * 100,
    maxCapacity: PuMax,
    utilization: PuMax > 0 ? (axial / PuMax) * 100 : 0
  };
}

// ============================================================================
// CANVAS DRAWING COMPONENT
// ============================================================================

interface CanvasFrameProps {
  nodes: NodeType[];
  members: MemberType[];
  diagramType?: 'none' | 'bmd' | 'sfd';
  scale?: number;
}

const CanvasFrame: React.FC<CanvasFrameProps> = ({ nodes, members, diagramType = 'none', scale = 1 }) => {
  const canvasRef = useRef<HTMLCanvasElement>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;

    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    // Clear canvas
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    // Calculate bounds
    const xs = nodes.map(n => n.x);
    const ys = nodes.map(n => n.y);
    const minX = Math.min(...xs);
    const maxX = Math.max(...xs);
    const minY = Math.min(...ys);
    const maxY = Math.max(...ys);

    const frameWidth = maxX - minX || 1;
    const frameHeight = maxY - minY || 1;
    const padding = 80;

    const scaleX = (canvas.width - 2 * padding) / frameWidth;
    const scaleY = (canvas.height - 2 * padding) / frameHeight;
    const drawScale = Math.min(scaleX, scaleY) * scale;

    const offsetX = padding + (canvas.width - 2 * padding - frameWidth * drawScale) / 2;
    const offsetY = padding + (canvas.height - 2 * padding - frameHeight * drawScale) / 2;

    const toCanvasX = (x: number) => offsetX + (x - minX) * drawScale;
    const toCanvasY = (y: number) => canvas.height - (offsetY + (y - minY) * drawScale);

    // Draw grid
    ctx.strokeStyle = '#1e3a5f';
    ctx.lineWidth = 0.5;
    const gridSpacing = 50;
    for (let x = 0; x < canvas.width; x += gridSpacing) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, canvas.height);
      ctx.stroke();
    }
    for (let y = 0; y < canvas.height; y += gridSpacing) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(canvas.width, y);
      ctx.stroke();
    }

    // Draw members
    ctx.strokeStyle = '#60a5fa';
    ctx.lineWidth = 4;
    ctx.lineCap = 'round';

    for (const member of members) {
      ctx.beginPath();
      ctx.moveTo(toCanvasX(member.nodeA.x), toCanvasY(member.nodeA.y));
      ctx.lineTo(toCanvasX(member.nodeB.x), toCanvasY(member.nodeB.y));
      ctx.stroke();
    }

    // Draw diagrams if requested
    if (diagramType !== 'none') {
      const analyzer = new FrameAnalyzer(nodes, members, false);
      const color = diagramType === 'bmd' ? '#f59e0b' : '#10b981';
      
      // Calculate max value for scaling
      let maxVal = 0;
      for (const member of members) {
        const data = analyzer.getDiagramData(member, diagramType);
        maxVal = Math.max(maxVal, ...data.map(d => Math.abs(d.value)));
      }

      const diagramScale = maxVal > 0 ? (Math.min(frameWidth, frameHeight) * drawScale * 0.15) / maxVal : 0;

      for (const member of members) {
        const data = analyzer.getDiagramData(member, diagramType, 50);
        
        ctx.strokeStyle = color;
        ctx.fillStyle = color + '40';
        ctx.lineWidth = 2;

        ctx.beginPath();
        data.forEach((point, i) => {
          const ratio = point.s / member.length;
          const x = member.nodeA.x + ratio * (member.nodeB.x - member.nodeA.x);
          const y = member.nodeA.y + ratio * (member.nodeB.y - member.nodeA.y);
          
          const offsetDist = point.value * diagramScale;
          const perpX = -Math.sin(member.angle) * offsetDist;
          const perpY = Math.cos(member.angle) * offsetDist;

          const canvasX = toCanvasX(x + perpX);
          const canvasY = toCanvasY(y + perpY);

          if (i === 0) ctx.moveTo(canvasX, canvasY);
          else ctx.lineTo(canvasX, canvasY);
        });
        ctx.stroke();

        // Fill
        ctx.beginPath();
        data.forEach((point, i) => {
          const ratio = point.s / member.length;
          const x = member.nodeA.x + ratio * (member.nodeB.x - member.nodeA.x);
          const y = member.nodeA.y + ratio * (member.nodeB.y - member.nodeA.y);
          
          const offsetDist = point.value * diagramScale;
          const perpX = -Math.sin(member.angle) * offsetDist;
          const perpY = Math.cos(member.angle) * offsetDist;

          const canvasX = toCanvasX(x + perpX);
          const canvasY = toCanvasY(y + perpY);

          if (i === 0) ctx.moveTo(canvasX, canvasY);
          else ctx.lineTo(canvasX, canvasY);
        });
        
        for (let i = data.length - 1; i >= 0; i--) {
          const point = data[i];
          const ratio = point.s / member.length;
          const x = member.nodeA.x + ratio * (member.nodeB.x - member.nodeA.x);
          const y = member.nodeA.y + ratio * (member.nodeB.y - member.nodeA.y);
          
          const canvasX = toCanvasX(x);
          const canvasY = toCanvasY(y);
          ctx.lineTo(canvasX, canvasY);
        }
        ctx.closePath();
        ctx.fill();
      }
    }

    // Draw supports
    for (const node of nodes) {
      const x = toCanvasX(node.x);
      const y = toCanvasY(node.y);
      const size = 20;

      if (node.supportType === 'pinned') {
        ctx.fillStyle = '#3b82f6';
        ctx.strokeStyle = '#1e40af';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(x, y);
        ctx.lineTo(x - size, y + size * 1.5);
        ctx.lineTo(x + size, y + size * 1.5);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();

        ctx.strokeStyle = '#1e40af';
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.moveTo(x - size * 1.2, y + size * 1.5);
        ctx.lineTo(x + size * 1.2, y + size * 1.5);
        ctx.stroke();
      } else if (node.supportType === 'fixed') {
        ctx.fillStyle = '#b45309';
        ctx.strokeStyle = '#78350f';
        ctx.lineWidth = 2;
        ctx.fillRect(x - size, y - size, size * 2, size * 2);
        ctx.strokeRect(x - size, y - size, size * 2, size * 2);

        ctx.strokeStyle = '#78350f';
        ctx.lineWidth = 1;
        for (let i = 0; i < 5; i++) {
          const offset = (i - 2) * size * 0.4;
          ctx.beginPath();
          ctx.moveTo(x - size, y + offset);
          ctx.lineTo(x + size, y + offset);
          ctx.stroke();
        }
      } else if (node.supportType === 'roller') {
        ctx.fillStyle = '#059669';
        ctx.strokeStyle = '#065f46';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(x, y);
        ctx.lineTo(x - size, y + size * 1.2);
        ctx.lineTo(x + size, y + size * 1.2);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();

        ctx.fillStyle = '#ffffff';
        ctx.strokeStyle = '#065f46';
        ctx.lineWidth = 1.5;
        
        ctx.beginPath();
        ctx.arc(x - size * 0.5, y + size * 1.6, size * 0.3, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        ctx.beginPath();
        ctx.arc(x + size * 0.5, y + size * 1.6, size * 0.3, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }
    }

    // Draw nodes
    for (const node of nodes) {
      const x = toCanvasX(node.x);
      const y = toCanvasY(node.y);

      ctx.fillStyle = '#f59e0b';
      ctx.strokeStyle = '#b45309';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(x, y, 8, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      // Node labels
      ctx.fillStyle = '#e0e7ff';
      ctx.font = 'bold 12px monospace';
      ctx.fillText(`${node.id}`, x + 12, y - 12);
    }

  }, [nodes, members, diagramType, scale]);

  return (
    <canvas
      ref={canvasRef}
      width={800}
      height={600}
      className="w-full h-full bg-slate-950 rounded-lg border-2 border-blue-900/50"
      style={{ imageRendering: 'crisp-edges' }}
    />
  );
};

// ============================================================================
// MAIN COMPONENT
// ============================================================================

export default function FrameAnalyzer() {
  const [E, setE] = useState(200);
  const [nodes, setNodes] = useState<NodeType[]>([
    { id: 0, x: 0, y: 0, supportType: 'fixed', theta: 0, reactionX: 0, reactionY: 0, reactionM: 0 },
    { id: 1, x: 0, y: 3, supportType: 'free', theta: 0, reactionX: 0, reactionY: 0, reactionM: 0 },
    { id: 2, x: 4, y: 3, supportType: 'free', theta: 0, reactionX: 0, reactionY: 0, reactionM: 0 },
    { id: 3, x: 4, y: 0, supportType: 'pinned', theta: 0, reactionX: 0, reactionY: 0, reactionM: 0 }
  ]);
  const [members, setMembers] = useState<MemberType[]>([]);
  const [canSway, setCanSway] = useState(false);
  const [designParams, setDesignParams] = useState<DesignParams>({
    fck: 25,
    fy: 415,
    beamWidth: 0.3,
    columnSize: 300,
    cover: 40
  });

  const [results, setResults] = useState<any>(null);
  const [viewMode, setViewMode] = useState<'structure' | 'bmd' | 'sfd'>('structure');
  const [activePanel, setActivePanel] = useState<'nodes' | 'members' | 'loads'>('nodes');

  const initializeMembers = () => {
    const newMembers: MemberType[] = [];
    
    // Create member between nodes 0 and 1 (left column)
    if (nodes[0] && nodes[1]) {
      const m1 = createMember(nodes[0], nodes[1], E * 1e9, 1e-6);
      newMembers.push(m1);
    }
    
    // Create member between nodes 1 and 2 (beam)
    if (nodes[1] && nodes[2]) {
      const m2 = createMember(nodes[1], nodes[2], E * 1e9, 1e-6);
      newMembers.push(m2);
    }
    
    // Create member between nodes 2 and 3 (right column)
    if (nodes[2] && nodes[3]) {
      const m3 = createMember(nodes[2], nodes[3], E * 1e9, 1e-6);
      newMembers.push(m3);
    }

    setMembers(newMembers);
  };

  const createMember = (nodeA: NodeType, nodeB: NodeType, E: number, I: number): MemberType => {
    const dx = nodeB.x - nodeA.x;
    const dy = nodeB.y - nodeA.y;
    const length = Math.sqrt(dx * dx + dy * dy);
    const angle = Math.atan2(dy, dx);
    const cosA = Math.cos(angle);
    const sinA = Math.sin(angle);

    return {
      nodeA,
      nodeB,
      E,
      I,
      EI: E * I,
      length,
      angle,
      cosA,
      sinA,
      isVertical: Math.abs(cosA) < 0.01,
      isHorizontal: Math.abs(sinA) < 0.01,
      loads: [],
      femAB: 0,
      femBA: 0,
      momentAB: 0,
      momentBA: 0,
      shearA: 0,
      shearB: 0,
      axialA: 0,
      axialB: 0
    };
  };

  useEffect(() => {
    initializeMembers();
  }, [nodes, E]);

  const addNode = () => {
    const newNode: NodeType = {
      id: nodes.length,
      x: 0,
      y: 0,
      supportType: 'free',
      theta: 0,
      reactionX: 0,
      reactionY: 0,
      reactionM: 0
    };
    setNodes([...nodes, newNode]);
  };

  const updateNode = (index: number, field: keyof NodeType, value: any) => {
    const newNodes = [...nodes];
    (newNodes[index] as any)[field] = value;
    setNodes(newNodes);
  };

  const addMember = () => {
    if (nodes.length < 2) return;
    const newMember = createMember(nodes[0], nodes[1], E * 1e9, 1e-6);
    setMembers([...members, newMember]);
  };

  const updateMemberNodes = (index: number, startIdx: number, endIdx: number) => {
    const newMembers = [...members];
    newMembers[index] = createMember(nodes[startIdx], nodes[endIdx], E * 1e9, newMembers[index].I);
    setMembers(newMembers);
  };

  const addLoad = (memberIndex: number) => {
    const newMembers = [...members];
    newMembers[memberIndex].loads.push({
      type: 'udl',
      magnitude: 10
    });
    setMembers(newMembers);
  };

  const updateLoad = (memberIndex: number, loadIndex: number, field: keyof LoadType, value: any) => {
    const newMembers = [...members];
    (newMembers[memberIndex].loads[loadIndex] as any)[field] = value;
    setMembers(newMembers);
  };

  const analyze = () => {
    try {
      const analyzer = new FrameAnalyzer(nodes, members, canSway);
      const swayDelta = analyzer.solve();

      const maxMomentBeam = Math.max(
        ...members.filter(m => m.isHorizontal).flatMap(m => [Math.abs(m.momentAB), Math.abs(m.momentBA)]),
        0
      );

      const maxAxialColumn = Math.max(
        ...members.filter(m => m.isVertical).flatMap(m => [Math.abs(m.axialA), Math.abs(m.axialB)]),
        0
      );

      const maxMomentColumn = Math.max(
        ...members.filter(m => m.isVertical).flatMap(m => [Math.abs(m.momentAB), Math.abs(m.momentBA)]),
        0
      );

      const beamDesign = maxMomentBeam > 0 ? designBeam(maxMomentBeam, designParams) : null;
      const columnDesign = (maxAxialColumn > 0 || maxMomentColumn > 0) 
        ? designColumn(maxAxialColumn, maxMomentColumn, designParams) 
        : null;

      setResults({
        swayDelta,
        maxMomentBeam,
        maxAxialColumn,
        maxMomentColumn,
        beamDesign,
        columnDesign,
        members: [...members],
        nodes: [...nodes]
      });
    } catch (error: any) {
      alert(`Analysis Error: ${error.message}`);
    }
  };

  return (
    <div className="min-h-screen bg-slate-950 text-slate-100" style={{
      backgroundImage: `
        linear-gradient(rgba(30, 58, 95, 0.1) 1px, transparent 1px),
        linear-gradient(90deg, rgba(30, 58, 95, 0.1) 1px, transparent 1px)
      `,
      backgroundSize: '20px 20px'
    }}>
      {/* Header */}
      <header className="border-b border-blue-900/50 bg-slate-900/80 backdrop-blur-md sticky top-0 z-50">
        <div className="px-8 py-5 flex items-center justify-between">
          <div>
            <h1 className="text-3xl font-bold text-blue-400 tracking-tight" style={{ fontFamily: 'Courier New, monospace' }}>
              2D FRAME ANALYZER
            </h1>
            <div className="flex items-center gap-4 mt-1">
              <span className="text-xs text-blue-400/60 uppercase tracking-widest">Slope-Deflection Method</span>
              <span className="text-xs text-amber-400/60">●</span>
              <span className="text-xs text-amber-400/60 uppercase tracking-widest">Structural Design Suite</span>
            </div>
          </div>
          <div className="flex gap-3">
            <button
              onClick={analyze}
              className="px-8 py-3 bg-blue-600 hover:bg-blue-500 text-white font-bold uppercase tracking-wider text-sm rounded border-2 border-blue-400 shadow-lg shadow-blue-900/50 transition-all transform hover:scale-105"
            >
              ⚙ Analyze
            </button>
          </div>
        </div>
      </header>

      <div className="flex">
        {/* Left Panel - Input Controls */}
        <aside className="w-96 border-r border-blue-900/50 bg-slate-900/50 backdrop-blur-sm overflow-y-auto" style={{ maxHeight: 'calc(100vh - 80px)' }}>
          <div className="p-6 space-y-6">
            {/* Material Properties */}
            <section>
              <h2 className="text-blue-400 text-sm font-bold uppercase tracking-widest mb-3 pb-2 border-b border-blue-800/50">
                Material
              </h2>
              <div>
                <label className="text-xs text-slate-400 uppercase">Young's Modulus (GPa)</label>
                <input
                  type="number"
                  value={E}
                  onChange={(e) => setE(parseFloat(e.target.value) || 200)}
                  className="w-full mt-1 px-3 py-2 bg-slate-800/50 border border-blue-800/50 rounded text-sm font-mono focus:border-blue-500 focus:outline-none focus:ring-1 focus:ring-blue-500"
                />
              </div>
            </section>

            {/* Tabs */}
            <div className="flex gap-1 bg-slate-800/30 p-1 rounded">
              {(['nodes', 'members', 'loads'] as const).map((panel) => (
                <button
                  key={panel}
                  onClick={() => setActivePanel(panel)}
                  className={`flex-1 px-3 py-2 text-xs uppercase font-bold tracking-wider rounded transition-all ${
                    activePanel === panel
                      ? 'bg-blue-600 text-white'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  {panel}
                </button>
              ))}
            </div>

            {/* Nodes Panel */}
            {activePanel === 'nodes' && (
              <section className="space-y-3">
                <div className="flex items-center justify-between">
                  <h3 className="text-amber-400 text-xs font-bold uppercase tracking-widest">Nodes</h3>
                  <button
                    onClick={addNode}
                    className="px-3 py-1 bg-amber-600/20 text-amber-400 border border-amber-600/50 rounded text-xs uppercase font-bold hover:bg-amber-600/30 transition-colors"
                  >
                    + Add
                  </button>
                </div>
                <div className="space-y-2 max-h-96 overflow-y-auto">
                  {nodes.map((node, idx) => (
                    <div key={node.id} className="p-3 bg-slate-800/40 border border-blue-800/30 rounded space-y-2">
                      <div className="text-xs font-bold text-amber-400">NODE {node.id}</div>
                      <div className="grid grid-cols-2 gap-2">
                        <div>
                          <label className="text-xs text-slate-500">X (m)</label>
                          <input
                            type="number"
                            value={node.x}
                            onChange={(e) => updateNode(idx, 'x', parseFloat(e.target.value) || 0)}
                            className="w-full mt-1 px-2 py-1 bg-slate-900/50 border border-blue-800/30 rounded text-xs font-mono"
                          />
                        </div>
                        <div>
                          <label className="text-xs text-slate-500">Y (m)</label>
                          <input
                            type="number"
                            value={node.y}
                            onChange={(e) => updateNode(idx, 'y', parseFloat(e.target.value) || 0)}
                            className="w-full mt-1 px-2 py-1 bg-slate-900/50 border border-blue-800/30 rounded text-xs font-mono"
                          />
                        </div>
                      </div>
                      <div>
                        <label className="text-xs text-slate-500">Support Type</label>
                        <select
                          value={node.supportType}
                          onChange={(e) => updateNode(idx, 'supportType', e.target.value)}
                          className="w-full mt-1 px-2 py-1 bg-slate-900/50 border border-blue-800/30 rounded text-xs"
                        >
                          <option value="free">Free</option>
                          <option value="pinned">Pinned</option>
                          <option value="fixed">Fixed</option>
                          <option value="roller">Roller</option>
                        </select>
                      </div>
                    </div>
                  ))}
                </div>
              </section>
            )}

            {/* Members Panel */}
            {activePanel === 'members' && (
              <section className="space-y-3">
                <div className="flex items-center justify-between">
                  <h3 className="text-amber-400 text-xs font-bold uppercase tracking-widest">Members</h3>
                  <button
                    onClick={addMember}
                    className="px-3 py-1 bg-amber-600/20 text-amber-400 border border-amber-600/50 rounded text-xs uppercase font-bold hover:bg-amber-600/30 transition-colors"
                  >
                    + Add
                  </button>
                </div>
                <div className="space-y-2 max-h-96 overflow-y-auto">
                  {members.map((member, idx) => (
                    <div key={idx} className="p-3 bg-slate-800/40 border border-blue-800/30 rounded space-y-2">
                      <div className="text-xs font-bold text-amber-400">MEMBER {idx}</div>
                      <div className="grid grid-cols-2 gap-2">
                        <div>
                          <label className="text-xs text-slate-500">Start Node</label>
                          <select
                            value={member.nodeA.id}
                            onChange={(e) => updateMemberNodes(idx, parseInt(e.target.value), member.nodeB.id)}
                            className="w-full mt-1 px-2 py-1 bg-slate-900/50 border border-blue-800/30 rounded text-xs"
                          >
                            {nodes.map(n => <option key={n.id} value={n.id}>{n.id}</option>)}
                          </select>
                        </div>
                        <div>
                          <label className="text-xs text-slate-500">End Node</label>
                          <select
                            value={member.nodeB.id}
                            onChange={(e) => updateMemberNodes(idx, member.nodeA.id, parseInt(e.target.value))}
                            className="w-full mt-1 px-2 py-1 bg-slate-900/50 border border-blue-800/30 rounded text-xs"
                          >
                            {nodes.map(n => <option key={n.id} value={n.id}>{n.id}</option>)}
                          </select>
                        </div>
                      </div>
                      <div className="text-xs text-slate-500">
                        Length: {member.length.toFixed(2)}m | {member.isVertical ? 'Vertical' : member.isHorizontal ? 'Horizontal' : 'Inclined'}
                      </div>
                    </div>
                  ))}
                </div>
              </section>
            )}

            {/* Loads Panel */}
            {activePanel === 'loads' && (
              <section className="space-y-3">
                <h3 className="text-amber-400 text-xs font-bold uppercase tracking-widest">Loads</h3>
                <div className="space-y-2 max-h-96 overflow-y-auto">
                  {members.map((member, mIdx) => (
                    <div key={mIdx} className="p-3 bg-slate-800/40 border border-blue-800/30 rounded space-y-2">
                      <div className="flex items-center justify-between">
                        <div className="text-xs font-bold text-blue-400">Member {mIdx} ({member.nodeA.id}→{member.nodeB.id})</div>
                        <button
                          onClick={() => addLoad(mIdx)}
                          className="px-2 py-1 bg-green-600/20 text-green-400 border border-green-600/50 rounded text-xs hover:bg-green-600/30"
                        >
                          +
                        </button>
                      </div>
                      {member.loads.map((load, lIdx) => (
                        <div key={lIdx} className="p-2 bg-slate-900/50 border border-green-800/30 rounded space-y-2">
                          <div className="text-xs text-green-400">Load {lIdx + 1}</div>
                          <select
                            value={load.type}
                            onChange={(e) => updateLoad(mIdx, lIdx, 'type', e.target.value)}
                            className="w-full px-2 py-1 bg-slate-800/50 border border-green-800/30 rounded text-xs"
                          >
                            <option value="point">Point</option>
                            <option value="udl">UDL</option>
                            <option value="vdl">VDL</option>
                          </select>
                          <div className="grid grid-cols-2 gap-2">
                            <div>
                              <label className="text-xs text-slate-500">Mag {load.type !== 'point' ? '(kN/m)' : '(kN)'}</label>
                              <input
                                type="number"
                                value={load.magnitude}
                                onChange={(e) => updateLoad(mIdx, lIdx, 'magnitude', parseFloat(e.target.value) || 0)}
                                className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-green-800/30 rounded text-xs font-mono"
                              />
                            </div>
                            {load.type === 'point' && (
                              <div>
                                <label className="text-xs text-slate-500">Position (m)</label>
                                <input
                                  type="number"
                                  value={load.position || 0}
                                  onChange={(e) => updateLoad(mIdx, lIdx, 'position', parseFloat(e.target.value) || 0)}
                                  className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-green-800/30 rounded text-xs font-mono"
                                />
                              </div>
                            )}
                            {load.type === 'vdl' && (
                              <div>
                                <label className="text-xs text-slate-500">End Mag (kN/m)</label>
                                <input
                                  type="number"
                                  value={load.magnitudeEnd || 0}
                                  onChange={(e) => updateLoad(mIdx, lIdx, 'magnitudeEnd', parseFloat(e.target.value) || 0)}
                                  className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-green-800/30 rounded text-xs font-mono"
                                />
                              </div>
                            )}
                          </div>
                        </div>
                      ))}
                    </div>
                  ))}
                </div>
              </section>
            )}

            {/* Analysis Options */}
            <section>
              <h3 className="text-amber-400 text-xs font-bold uppercase tracking-widest mb-3">Options</h3>
              <label className="flex items-center gap-2 cursor-pointer">
                <input
                  type="checkbox"
                  checked={canSway}
                  onChange={(e) => setCanSway(e.target.checked)}
                  className="w-4 h-4"
                />
                <span className="text-sm text-slate-300">Allow Frame Sway</span>
              </label>
            </section>

            {/* Design Parameters */}
            <section className="space-y-3">
              <h3 className="text-amber-400 text-xs font-bold uppercase tracking-widest">Design Params</h3>
              <div className="grid grid-cols-2 gap-2">
                <div>
                  <label className="text-xs text-slate-500">fck (MPa)</label>
                  <input
                    type="number"
                    value={designParams.fck}
                    onChange={(e) => setDesignParams({...designParams, fck: parseFloat(e.target.value) || 25})}
                    className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-amber-800/30 rounded text-xs font-mono"
                  />
                </div>
                <div>
                  <label className="text-xs text-slate-500">fy (MPa)</label>
                  <input
                    type="number"
                    value={designParams.fy}
                    onChange={(e) => setDesignParams({...designParams, fy: parseFloat(e.target.value) || 415})}
                    className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-amber-800/30 rounded text-xs font-mono"
                  />
                </div>
                <div>
                  <label className="text-xs text-slate-500">Beam W (m)</label>
                  <input
                    type="number"
                    value={designParams.beamWidth}
                    onChange={(e) => setDesignParams({...designParams, beamWidth: parseFloat(e.target.value) || 0.3})}
                    className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-amber-800/30 rounded text-xs font-mono"
                  />
                </div>
                <div>
                  <label className="text-xs text-slate-500">Col Size (mm)</label>
                  <input
                    type="number"
                    value={designParams.columnSize}
                    onChange={(e) => setDesignParams({...designParams, columnSize: parseFloat(e.target.value) || 300})}
                    className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-amber-800/30 rounded text-xs font-mono"
                  />
                </div>
              </div>
            </section>
          </div>
        </aside>

        {/* Main Content Area */}
        <main className="flex-1 p-8 space-y-6">
          {/* View Selector */}
          <div className="flex gap-2 bg-slate-900/50 p-2 rounded-lg border border-blue-900/50 w-fit">
            {(['structure', 'bmd', 'sfd'] as const).map((mode) => (
              <button
                key={mode}
                onClick={() => setViewMode(mode)}
                className={`px-6 py-2 text-sm uppercase font-bold tracking-wider rounded transition-all ${
                  viewMode === mode
                    ? 'bg-blue-600 text-white shadow-lg'
                    : 'text-slate-400 hover:text-slate-200 hover:bg-slate-800/50'
                }`}
              >
                {mode === 'bmd' ? 'BMD' : mode === 'sfd' ? 'SFD' : 'Structure'}
              </button>
            ))}
          </div>

          {/* Canvas Visualization */}
          <div className="bg-slate-900/30 rounded-lg border-2 border-blue-900/50 p-4">
            <CanvasFrame
              nodes={nodes}
              members={members}
              diagramType={viewMode === 'structure' ? 'none' : viewMode}
            />
          </div>

          {/* Results */}
          {results && (
            <>
              {/* Summary Cards */}
              <div className="grid grid-cols-4 gap-4">
                <div className="p-4 bg-gradient-to-br from-blue-900/30 to-blue-900/10 border border-blue-700/50 rounded-lg">
                  <div className="text-xs text-blue-400 uppercase tracking-widest mb-1">Max Beam Moment</div>
                  <div className="text-2xl font-bold text-blue-300">{results.maxMomentBeam.toFixed(2)}</div>
                  <div className="text-xs text-slate-500">kN·m</div>
                </div>
                <div className="p-4 bg-gradient-to-br from-amber-900/30 to-amber-900/10 border border-amber-700/50 rounded-lg">
                  <div className="text-xs text-amber-400 uppercase tracking-widest mb-1">Max Column Axial</div>
                  <div className="text-2xl font-bold text-amber-300">{results.maxAxialColumn.toFixed(2)}</div>
                  <div className="text-xs text-slate-500">kN</div>
                </div>
                <div className="p-4 bg-gradient-to-br from-green-900/30 to-green-900/10 border border-green-700/50 rounded-lg">
                  <div className="text-xs text-green-400 uppercase tracking-widest mb-1">Max Column Moment</div>
                  <div className="text-2xl font-bold text-green-300">{results.maxMomentColumn.toFixed(2)}</div>
                  <div className="text-xs text-slate-500">kN·m</div>
                </div>
                <div className="p-4 bg-gradient-to-br from-purple-900/30 to-purple-900/10 border border-purple-700/50 rounded-lg">
                  <div className="text-xs text-purple-400 uppercase tracking-widest mb-1">Sway Displacement</div>
                  <div className="text-2xl font-bold text-purple-300">{(results.swayDelta * 1000).toFixed(2)}</div>
                  <div className="text-xs text-slate-500">mm</div>
                </div>
              </div>

              {/* Member Results Table */}
              <div className="bg-slate-900/30 rounded-lg border border-blue-900/50 p-6">
                <h3 className="text-blue-400 text-sm font-bold uppercase tracking-widest mb-4">Member Forces</h3>
                <div className="overflow-x-auto">
                  <table className="w-full text-sm">
                    <thead>
                      <tr className="border-b border-blue-800/50">
                        <th className="px-4 py-2 text-left text-amber-400">Member</th>
                        <th className="px-4 py-2 text-right text-blue-400">M_AB (kN·m)</th>
                        <th className="px-4 py-2 text-right text-blue-400">M_BA (kN·m)</th>
                        <th className="px-4 py-2 text-right text-green-400">V_A (kN)</th>
                        <th className="px-4 py-2 text-right text-green-400">V_B (kN)</th>
                      </tr>
                    </thead>
                    <tbody className="font-mono text-xs">
                      {results.members.map((m: MemberType, i: number) => (
                        <tr key={i} className="border-b border-slate-800/50 hover:bg-slate-800/30">
                          <td className="px-4 py-2 text-amber-300">{m.nodeA.id} → {m.nodeB.id}</td>
                          <td className="px-4 py-2 text-right">{m.momentAB.toFixed(3)}</td>
                          <td className="px-4 py-2 text-right">{m.momentBA.toFixed(3)}</td>
                          <td className="px-4 py-2 text-right">{m.shearA.toFixed(3)}</td>
                          <td className="px-4 py-2 text-right">{m.shearB.toFixed(3)}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
              </div>

              {/* Design Results */}
              <div className="grid grid-cols-2 gap-6">
                {results.beamDesign && (
                  <div className="bg-gradient-to-br from-blue-900/20 to-slate-900/20 rounded-lg border border-blue-700/50 p-6">
                    <h3 className="text-blue-400 text-sm font-bold uppercase tracking-widest mb-4">Beam Design</h3>
                    <div className="space-y-3">
                      <div className="flex justify-between">
                        <span className="text-slate-400 text-sm">Total Depth:</span>
                        <span className="text-blue-300 font-bold">{results.beamDesign.depth} mm</span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-slate-400 text-sm">Effective Depth:</span>
                        <span className="text-blue-300 font-bold">{results.beamDesign.effDepth.toFixed(0)} mm</span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-slate-400 text-sm">Steel Area:</span>
                        <span className="text-blue-300 font-bold">{results.beamDesign.steelArea.toFixed(0)} mm²</span>
                      </div>
                      <div className="pt-2 border-t border-blue-800/30">
                        <span className="text-xs text-amber-400">{results.beamDesign.sectionType}</span>
                      </div>
                    </div>
                  </div>
                )}

                {results.columnDesign && (
                  <div className="bg-gradient-to-br from-amber-900/20 to-slate-900/20 rounded-lg border border-amber-700/50 p-6">
                    <h3 className="text-amber-400 text-sm font-bold uppercase tracking-widest mb-4">Column Design</h3>
                    <div className="space-y-3">
                      <div className="flex justify-between">
                        <span className="text-slate-400 text-sm">Section Size:</span>
                        <span className="text-amber-300 font-bold">{results.columnDesign.size} mm</span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-slate-400 text-sm">Steel Area:</span>
                        <span className="text-amber-300 font-bold">{results.columnDesign.steelArea.toFixed(0)} mm²</span>
                      </div>
                      <div className="flex justify-between">
                        <span className="text-slate-400 text-sm">Steel %:</span>
                        <span className="text-amber-300 font-bold">{results.columnDesign.steelPercentage.toFixed(2)}%</span>
                      </div>
                      <div className="pt-2">
                        <div className="text-xs text-slate-500 mb-1">Utilization: {results.columnDesign.utilization.toFixed(1)}%</div>
                        <div className="w-full bg-slate-800 rounded-full h-2">
                          <div
                            className="bg-gradient-to-r from-amber-600 to-amber-400 h-2 rounded-full transition-all"
                            style={{ width: `${Math.min(results.columnDesign.utilization, 100)}%` }}
                          />
                        </div>
                      </div>
                    </div>
                  </div>
                )}
              </div>
            </>
          )}
        </main>
      </div>

      <style>{`
        * {
          scrollbar-width: thin;
          scrollbar-color: rgba(59, 130, 246, 0.3) rgba(15, 23, 42, 0.5);
        }
        *::-webkit-scrollbar {
          width: 8px;
          height: 8px;
        }
        *::-webkit-scrollbar-track {
          background: rgba(15, 23, 42, 0.5);
        }
        *::-webkit-scrollbar-thumb {
          background: rgba(59, 130, 246, 0.3);
          border-radius: 4px;
        }
        *::-webkit-scrollbar-thumb:hover {
          background: rgba(59, 130, 246, 0.5);
        }
      `}</style>
    </div>
  );
}
