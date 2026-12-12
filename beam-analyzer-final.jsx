import React, { useState } from 'react';
import { AreaChart, Area, XAxis, YAxis, CartesianGrid, Tooltip, ResponsiveContainer } from 'recharts';

// ============================================================================
// STRUCTURAL ANALYSIS ENGINE
// ============================================================================

class StructuralAnalyzer {
  constructor(nodes, E, I_base, loads) {
    this.nodes = nodes.sort((a, b) => a.position - b.position);
    this.E = E * 1e9;
    this.I_base = I_base * 1e-6;
    this.loads = loads;
    this.elements = [];
    
    for (let i = 0; i < this.nodes.length - 1; i++) {
      const I_mult = this.nodes[i].I || 1;
      const length = this.nodes[i + 1].position - this.nodes[i].position;
      
      // Validation: check for zero or negative length
      if (length <= 0) {
        throw new Error(`Invalid span length between nodes ${i} and ${i + 1}. Check node positions.`);
      }
      
      // Validation: check for valid I multiplier
      if (I_mult <= 0 || isNaN(I_mult)) {
        throw new Error(`Invalid I multiplier at node ${i}. Must be positive.`);
      }
      
      this.elements.push({
        startNode: this.nodes[i],
        endNode: this.nodes[i + 1],
        length: length,
        stiffness: this.E * this.I_base * I_mult,
        momentStart: 0,
        momentEnd: 0,
        shearStart: 0,
        shearEnd: 0
      });
    }
  }

  calculateFixedEndMoments(element) {
    let femI = 0, femJ = 0;
    const L = element.length;
    const xi = element.startNode.position;

    for (const load of this.loads) {
      if (load.loadType === 'point') {
        if (xi <= load.position && load.position <= xi + L) {
          const a = load.position - xi;
          const b = L - a;
          femI -= (load.magnitude * a * b * b) / (L * L);
          femJ += (load.magnitude * a * a * b) / (L * L);
        }
      } else if (load.loadType === 'udl' && load.endPosition) {
        const start = Math.max(load.position, xi);
        const end = Math.min(load.endPosition, xi + L);
        if (start < end) {
          const w = load.magnitude;
          const c = end - start;
          if (Math.abs(c - L) < 1e-5) {
            femI -= (w * L * L) / 12;
            femJ += (w * L * L) / 12;
          } else {
            const P = w * c;
            const xc = start - xi + c / 2;
            const bc = L - xc;
            femI -= (P * xc * bc * bc) / (L * L);
            femJ += (P * xc * xc * bc) / (L * L);
          }
        }
      } else if (load.loadType === 'vdl' && load.endPosition && load.endMagnitude !== undefined) {
        const start = Math.max(load.position, xi);
        const end = Math.min(load.endPosition, xi + L);
        if (start < end) {
          const totalLen = load.endPosition - load.position;
          const w1 = load.magnitude;
          const w2 = load.endMagnitude;
          
          const ratioStart = totalLen > 1e-6 ? (start - load.position) / totalLen : 0;
          const wStart = w1 + ratioStart * (w2 - w1);
          const ratioEnd = totalLen > 1e-6 ? (end - load.position) / totalLen : 1;
          const wEnd = w1 + ratioEnd * (w2 - w1);
          
          const a = start - xi;
          const c = end - start;
          
          if (Math.abs(a) < 1e-6 && Math.abs(c - L) < 1e-6) {
            femI -= (3 * wStart + 2 * wEnd) * L * L / 60;
            femJ += (2 * wStart + 3 * wEnd) * L * L / 60;
          } else {
            const Ptotal = (wStart + wEnd) / 2 * c;
            const cBar = Math.abs(wStart + wEnd) > 1e-6 
              ? (wStart + 2 * wEnd) * c / (3 * (wStart + wEnd))
              : c / 2;
            const xc = a + cBar;
            const bc = L - xc;
            femI -= (Ptotal * xc * bc * bc) / (L * L);
            femJ += (Ptotal * xc * xc * bc) / (L * L);
          }
        }
      }
    }

    return [femI, femJ];
  }

  getCantileverMoment(node, side) {
    let moment = 0;
    let targetElem = null;

    if (side === 'left') {
      targetElem = this.elements.find(e => 
        e.endNode === node && e.startNode.supportType === 'free'
      ) || null;
    } else {
      targetElem = this.elements.find(e => 
        e.startNode === node && e.endNode.supportType === 'free'
      ) || null;
    }

    if (!targetElem) return 0;

    const refPoint = side === 'left' ? targetElem.endNode.position : targetElem.startNode.position;

    for (const load of this.loads) {
      if (load.loadType === 'point') {
        if (targetElem.startNode.position <= load.position && 
            load.position <= targetElem.endNode.position) {
          const dist = Math.abs(refPoint - load.position);
          moment += load.magnitude * dist;
        }
      } else if (load.loadType === 'udl' && load.endPosition) {
        const s = Math.max(load.position, targetElem.startNode.position);
        const e = Math.min(load.endPosition, targetElem.endNode.position);
        if (s < e) {
          const length = e - s;
          const centroid = s + length / 2;
          const dist = Math.abs(refPoint - centroid);
          moment += (load.magnitude * length) * dist;
        }
      } else if (load.loadType === 'vdl' && load.endPosition && load.endMagnitude !== undefined) {
        const s = Math.max(load.position, targetElem.startNode.position);
        const e = Math.min(load.endPosition, targetElem.endNode.position);
        if (s < e) {
          const totalLen = load.endPosition - load.position;
          const w1 = load.magnitude;
          const w2 = load.endMagnitude;
          
          const ratioStart = totalLen > 1e-6 ? (s - load.position) / totalLen : 0;
          const wStart = w1 + ratioStart * (w2 - w1);
          const ratioEnd = totalLen > 1e-6 ? (e - load.position) / totalLen : 1;
          const wEnd = w1 + ratioEnd * (w2 - w1);
          
          const length = e - s;
          const Ptotal = (wStart + wEnd) / 2 * length;
          const cBar = Math.abs(wStart + wEnd) > 1e-6 
            ? (wStart + 2 * wEnd) * length / (3 * (wStart + wEnd))
            : length / 2;
          const centroid = s + cBar;
          const dist = Math.abs(refPoint - centroid);
          moment += Ptotal * dist;
        }
      }
    }

    return moment;
  }

  solve() {
    const dofNodes = this.nodes.filter(n => 
      n.supportType === 'pinned' || n.supportType === 'roller'
    );
    const n = dofNodes.length;

    if (n === 0) return;

    const K = Array(n).fill(0).map(() => Array(n).fill(0));
    const F = Array(n).fill(0);
    const nodeIndexMap = new Map(dofNodes.map((node, idx) => [node.id, idx]));

    for (const elem of this.elements) {
      if (elem.startNode.supportType === 'free' || elem.endNode.supportType === 'free') 
        continue;

      const k = 2 * elem.stiffness / elem.length;
      const [femI, femJ] = this.calculateFixedEndMoments(elem);

      const iIdx = nodeIndexMap.get(elem.startNode.id);
      const jIdx = nodeIndexMap.get(elem.endNode.id);

      if (iIdx !== undefined) {
        K[iIdx][iIdx] += 2 * k;
        F[iIdx] -= femI;
        if (jIdx !== undefined) K[iIdx][jIdx] += k;
      }

      if (jIdx !== undefined) {
        K[jIdx][jIdx] += 2 * k;
        F[jIdx] -= femJ;
        if (iIdx !== undefined) K[jIdx][iIdx] += k;
      }
    }

    for (let i = 0; i < dofNodes.length; i++) {
      const mLeft = this.getCantileverMoment(dofNodes[i], 'left');
      const mRight = this.getCantileverMoment(dofNodes[i], 'right');
      F[i] += mLeft + mRight;
    }

    const thetas = this.solveLinearSystem(K, F);
    dofNodes.forEach((node, i) => node.rotation = thetas[i]);

    for (const elem of this.elements) {
      const k = 2 * elem.stiffness / elem.length;
      const [femI, femJ] = this.calculateFixedEndMoments(elem);

      if (elem.startNode.supportType === 'free') {
        elem.momentStart = 0;
        elem.momentEnd = -this.getCantileverMoment(elem.endNode, 'left');
      } else if (elem.endNode.supportType === 'free') {
        elem.momentStart = -this.getCantileverMoment(elem.startNode, 'right');
        elem.momentEnd = 0;
      } else {
        elem.momentStart = femI + k * (2 * elem.startNode.rotation + elem.endNode.rotation);
        elem.momentEnd = femJ + k * (elem.startNode.rotation + 2 * elem.endNode.rotation);
      }

      let totalLoad = 0;
      let momentAboutJ = 0;

      for (const load of this.loads) {
        if (load.loadType === 'point') {
          if (elem.startNode.position <= load.position && 
              load.position <= elem.endNode.position) {
            const distFromJ = elem.endNode.position - load.position;
            momentAboutJ += load.magnitude * distFromJ;
            totalLoad += load.magnitude;
          }
        } else if (load.loadType === 'udl' && load.endPosition) {
          const s = Math.max(load.position, elem.startNode.position);
          const e = Math.min(load.endPosition, elem.endNode.position);
          if (s < e) {
            const P = load.magnitude * (e - s);
            const centroid = s + (e - s) / 2;
            const distFromJ = elem.endNode.position - centroid;
            momentAboutJ += P * distFromJ;
            totalLoad += P;
          }
        } else if (load.loadType === 'vdl' && load.endPosition && load.endMagnitude !== undefined) {
          const s = Math.max(load.position, elem.startNode.position);
          const e = Math.min(load.endPosition, elem.endNode.position);
          if (s < e) {
            const totalLen = load.endPosition - load.position;
            const w1 = load.magnitude;
            const w2 = load.endMagnitude;
            
            const ratioStart = totalLen > 1e-6 ? (s - load.position) / totalLen : 0;
            const wStart = w1 + ratioStart * (w2 - w1);
            const ratioEnd = totalLen > 1e-6 ? (e - load.position) / totalLen : 1;
            const wEnd = w1 + ratioEnd * (w2 - w1);
            
            const length = e - s;
            const P = (wStart + wEnd) / 2 * length;
            const cBar = Math.abs(wStart + wEnd) > 1e-6 
              ? (wStart + 2 * wEnd) * length / (3 * (wStart + wEnd))
              : length / 2;
            const centroid = s + cBar;
            const distFromJ = elem.endNode.position - centroid;
            momentAboutJ += P * distFromJ;
            totalLoad += P;
          }
        }
      }

      elem.shearStart = (momentAboutJ - (elem.momentStart + elem.momentEnd)) / elem.length;
      elem.shearEnd = -(totalLoad - elem.shearStart);
    }

    for (const node of this.nodes) {
      if (node.supportType === 'free') continue;
      let reaction = 0;
      for (const elem of this.elements) {
        if (elem.startNode === node) reaction += elem.shearStart;
        if (elem.endNode === node) reaction -= elem.shearEnd;
      }
      node.reaction = reaction;
    }
  }

  solveLinearSystem(A, b) {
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

      // Check for singular matrix
      if (Math.abs(augmented[i][i]) < 1e-10) {
        throw new Error('Unstable structure - check support conditions and span lengths');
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
      
      // Additional check
      if (Math.abs(augmented[i][i]) < 1e-10) {
        throw new Error('Singular matrix - structure is unstable');
      }
      
      x[i] /= augmented[i][i];
      
      // Check for NaN
      if (isNaN(x[i])) {
        throw new Error('Calculation error - check input values');
      }
    }

    return x;
  }

  calculateDiagrams(numPoints = 500) {
    const span = this.nodes[this.nodes.length - 1].position - this.nodes[0].position;
    const shearData = [];
    const momentData = [];
    let maxMoment = 0;

    for (let i = 0; i <= numPoints; i++) {
      const x = this.nodes[0].position + (span * i) / numPoints;
      
      let shear = 0;
      let moment = 0;

      for (const node of this.nodes) {
        if (node.position <= x && node.supportType !== 'free') {
          shear += node.reaction;
          moment += node.reaction * (x - node.position);
        }
      }

      for (const load of this.loads) {
        if (load.loadType === 'point' && load.position <= x) {
          shear -= load.magnitude;
          moment -= load.magnitude * (x - load.position);
        } else if (load.loadType === 'udl' && load.endPosition && load.position <= x) {
          const endLoad = Math.min(x, load.endPosition);
          if (endLoad > load.position) {
            const length = endLoad - load.position;
            const P = load.magnitude * length;
            const centroid = load.position + length / 2;
            shear -= P;
            moment -= P * (x - centroid);
          }
        } else if (load.loadType === 'vdl' && load.endPosition && 
                   load.endMagnitude !== undefined && load.position <= x) {
          const endLoad = Math.min(x, load.endPosition);
          if (endLoad > load.position) {
            const length = endLoad - load.position;
            const totalLen = load.endPosition - load.position;
            const w1 = load.magnitude;
            const w2 = load.endMagnitude;
            
            const ratioEnd = totalLen > 1e-6 ? length / totalLen : 1;
            const wEnd = w1 + ratioEnd * (w2 - w1);
            
            const P = (w1 + wEnd) / 2 * length;
            const cBar = Math.abs(w1 + wEnd) > 1e-6 
              ? (w1 + 2 * wEnd) * length / (3 * (w1 + wEnd))
              : length / 2;
            const centroid = load.position + cBar;
            shear -= P;
            moment -= P * (x - centroid);
          }
        }
      }

      shearData.push({ x, value: shear });
      momentData.push({ x, value: moment });
      maxMoment = Math.max(maxMoment, Math.abs(moment));
    }

    return { shear: shearData, moment: momentData, maxMoment };
  }
}

// ============================================================================
// DESIGN CALCULATORS
// ============================================================================

function designConcreteBeam(maxMoment, params) {
  const fck = params.fck || 25;
  const fy = params.fy || 415;
  const b = (params.beamWidth || 0.3) * 1000;
  const cover = params.cover || 40;
  const dia = params.barDia || 16;

  const fcd = 0.67 * fck / 1.5;
  const fyd = fy / 1.15;

  const xuMaxRatio = 0.0035 / (0.0055 + 0.87 * fy / 200000);
  const MuLimRatio = 0.36 * xuMaxRatio * (1 - 0.42 * xuMaxRatio) * fcd;

  const Mdesign = Math.abs(maxMoment) * 1e6;
  const dReq = Math.sqrt(Mdesign / (MuLimRatio * b));
  let D = dReq + cover + dia / 2;
  D = Math.ceil(D / 25) * 25;
  const d = D - cover - dia / 2;

  const MuLim = MuLimRatio * b * d * d;
  let Ast, Asc, sectionType;

  if (Mdesign <= MuLim) {
    const p = Mdesign / (b * d * d * fcd);
    Ast = (b * d * fcd / fyd) * (1 - Math.sqrt(1 - 4.6 * p));
    Asc = 0;
    sectionType = "Singly Reinforced";
  } else {
    const Ast1 = MuLimRatio * b * d * fcd / fyd;
    const Mu2 = Mdesign - MuLim;
    const dPrime = cover + dia;
    Asc = Mu2 / (fyd * (d - dPrime));
    Ast = Ast1 + Asc;
    sectionType = "Doubly Reinforced";
  }

  const AstMin = 0.85 * b * d / fy;
  Ast = Math.max(Ast, AstMin);

  const numBars = Math.ceil(Ast / (Math.PI * dia * dia / 4));
  const providedArea = numBars * (Math.PI * dia * dia / 4);

  return {
    depth: D,
    effDepth: d,
    steelArea: Ast,
    compSteel: Asc,
    sectionType,
    numBars,
    providedArea
  };
}

function designSteelBeam(maxMoment, params) {
  const fy = params.fySteelMpa || 250;
  const fd = fy / 1.1;
  const Mdesign = Math.abs(maxMoment);
  const ZreqCm3 = (Mdesign * 1e6) / fd / 1000;

  const sections = {
    'ISMB 100': 87.4, 'ISMB 125': 139, 'ISMB 150': 197, 'ISMB 175': 267,
    'ISMB 200': 353, 'ISMB 225': 453, 'ISMB 250': 571, 'ISMB 300': 788,
    'ISMB 350': 1051, 'ISMB 400': 1377, 'ISMB 450': 1753, 'ISMB 500': 2194,
    'ISMB 550': 2691, 'ISMB 600': 3277
  };

  let selectedSection = 'Custom (> ISMB 600)';
  let utilization = 100;

  for (const [section, Z] of Object.entries(sections)) {
    if (Z >= ZreqCm3) {
      selectedSection = section;
      utilization = (ZreqCm3 / Z) * 100;
      break;
    }
  }

  return { requiredZ: ZreqCm3, section: selectedSection, utilization };
}

// ============================================================================
// STYLES
// ============================================================================

const styles = {
  container: {
    minHeight: '100vh',
    background: 'linear-gradient(135deg, #0f172a 0%, #1e293b 50%, #0f172a 100%)',
    color: '#f1f5f9',
    fontFamily: 'monospace',
    position: 'relative'
  },
  gridBg: {
    position: 'fixed',
    inset: 0,
    opacity: 0.1,
    pointerEvents: 'none',
    backgroundImage: 'linear-gradient(cyan 1px, transparent 1px), linear-gradient(90deg, cyan 1px, transparent 1px)',
    backgroundSize: '40px 40px'
  },
  header: {
    borderBottom: '1px solid rgba(6, 182, 212, 0.3)',
    background: 'rgba(15, 23, 42, 0.5)',
    backdropFilter: 'blur(10px)',
    padding: '1.5rem',
    position: 'sticky',
    top: 0,
    zIndex: 1000
  },
  title: {
    fontSize: '2rem',
    fontWeight: 'bold',
    background: 'linear-gradient(to right, #22d3ee, #fb923c)',
    WebkitBackgroundClip: 'text',
    WebkitTextFillColor: 'transparent',
    marginBottom: '0.25rem'
  },
  subtitle: {
    fontSize: '0.75rem',
    color: 'rgba(6, 182, 212, 0.6)',
    letterSpacing: '0.1em'
  },
  analyzeBtn: {
    padding: '0.75rem 2rem',
    background: 'linear-gradient(to right, #06b6d4, #fb923c)',
    color: '#0f172a',
    fontWeight: 'bold',
    borderRadius: '0.5rem',
    border: 'none',
    cursor: 'pointer',
    fontSize: '0.875rem',
    letterSpacing: '0.05em',
    transition: 'transform 0.3s'
  },
  sidebar: {
    width: '24rem',
    borderRight: '1px solid rgba(6, 182, 212, 0.3)',
    background: 'rgba(15, 23, 42, 0.3)',
    backdropFilter: 'blur(10px)',
    padding: '1.5rem',
    overflowY: 'auto',
    height: 'calc(100vh - 100px)',
    position: 'sticky',
    top: '100px'
  },
  sectionTitle: {
    color: '#22d3ee',
    fontSize: '0.875rem',
    fontWeight: 'bold',
    letterSpacing: '0.1em',
    marginBottom: '1rem',
    paddingBottom: '0.5rem',
    borderBottom: '1px solid rgba(6, 182, 212, 0.3)',
    display: 'flex',
    alignItems: 'center',
    gap: '0.5rem'
  },
  input: {
    width: '100%',
    padding: '0.5rem 0.75rem',
    background: 'rgba(30, 41, 59, 0.5)',
    border: '1px solid rgba(6, 182, 212, 0.3)',
    borderRadius: '0.25rem',
    color: '#f1f5f9',
    fontSize: '0.875rem',
    outline: 'none'
  },
  label: {
    fontSize: '0.75rem',
    color: '#94a3b8',
    textTransform: 'uppercase',
    letterSpacing: '0.05em',
    marginBottom: '0.25rem',
    display: 'block'
  },
  select: {
    width: '100%',
    padding: '0.5rem',
    background: 'rgba(30, 41, 59, 0.5)',
    border: '1px solid rgba(6, 182, 212, 0.3)',
    borderRadius: '0.25rem',
    color: '#f1f5f9',
    fontSize: '0.875rem'
  },
  card: {
    padding: '1rem',
    background: 'rgba(30, 41, 59, 0.3)',
    border: '1px solid rgba(6, 182, 212, 0.2)',
    borderRadius: '0.5rem',
    marginBottom: '0.75rem'
  },
  tab: {
    padding: '0.5rem 1rem',
    fontSize: '0.75rem',
    textTransform: 'uppercase',
    letterSpacing: '0.05em',
    border: 'none',
    background: 'transparent',
    color: '#64748b',
    cursor: 'pointer',
    borderBottom: '2px solid transparent',
    transition: 'all 0.3s'
  },
  tabActive: {
    background: 'rgba(6, 182, 212, 0.2)',
    color: '#22d3ee',
    borderBottomColor: '#22d3ee'
  },
  button: {
    padding: '0.25rem 0.75rem',
    background: 'rgba(251, 146, 60, 0.2)',
    color: '#fb923c',
    border: '1px solid rgba(251, 146, 60, 0.5)',
    borderRadius: '0.25rem',
    cursor: 'pointer',
    fontSize: '0.75rem',
    transition: 'background 0.3s'
  },
  deleteBtn: {
    color: '#ef4444',
    background: 'transparent',
    border: 'none',
    cursor: 'pointer',
    fontSize: '0.75rem'
  },
  mainContent: {
    flex: 1,
    padding: '2rem',
    overflowY: 'auto'
  },
  resultCard: {
    padding: '1.5rem',
    background: 'rgba(30, 41, 59, 0.3)',
    border: '1px solid rgba(6, 182, 212, 0.3)',
    borderRadius: '0.5rem',
    backdropFilter: 'blur(10px)'
  },
  metricLabel: {
    fontSize: '0.75rem',
    color: '#22d3ee',
    textTransform: 'uppercase',
    letterSpacing: '0.1em',
    marginBottom: '0.5rem'
  },
  metricValue: {
    fontSize: '2rem',
    fontWeight: 'bold',
    color: '#fb923c'
  },
  metricUnit: {
    fontSize: '0.75rem',
    color: '#64748b',
    marginTop: '0.25rem'
  }
};

// ============================================================================
// REACT COMPONENT
// ============================================================================

export default function App() {
  const [totalLength, setTotalLength] = useState(10);
  const [youngModulus, setYoungModulus] = useState(200);
  const [momentInertia, setMomentInertia] = useState(1);
  const [nodes, setNodes] = useState([
    { id: 0, position: 0, supportType: 'pinned', rotation: 0, reaction: 0, I: 1 },
    { id: 1, position: 5, supportType: 'roller', rotation: 0, reaction: 0, I: 1 },
    { id: 2, position: 10, supportType: 'pinned', rotation: 0, reaction: 0, I: 1 }
  ]);
  const [loads, setLoads] = useState([
    { id: 0, loadType: 'point', magnitude: 10, position: 2.5 }
  ]);
  const [designParams, setDesignParams] = useState({
    material: 'concrete',
    fck: 25,
    fy: 415,
    beamWidth: 0.3,
    cover: 40,
    barDia: 16,
    fySteelMpa: 250
  });

  const [results, setResults] = useState(null);
  const [activeTab, setActiveTab] = useState('nodes');

  const addNode = () => {
    const newId = nodes.length;
    const newPos = nodes.length > 0 ? nodes[nodes.length - 1].position + 2 : 0;
    setNodes([...nodes, {
      id: newId,
      position: newPos,
      supportType: 'roller',
      rotation: 0,
      reaction: 0,
      I: 1
    }]);
  };

  const updateNode = (index, field, value) => {
    const newNodes = [...nodes];
    newNodes[index][field] = value;
    setNodes(newNodes);
  };

  const deleteNode = (index) => {
    if (nodes.length <= 2) {
      alert('Need at least 2 nodes!');
      return;
    }
    const newNodes = nodes.filter((_, i) => i !== index);
    newNodes.forEach((n, i) => n.id = i);
    setNodes(newNodes);
  };

  const analyze = () => {
    try {
      const analyzer = new StructuralAnalyzer([...nodes], youngModulus, momentInertia, loads);
      analyzer.solve();
      const diagrams = analyzer.calculateDiagrams(500);
      
      let designResult;
      if (designParams.material === 'concrete') {
        designResult = designConcreteBeam(diagrams.maxMoment, designParams);
      } else {
        designResult = designSteelBeam(diagrams.maxMoment, designParams);
      }

      setResults({
        nodes: [...nodes],
        shearData: diagrams.shear,
        momentData: diagrams.moment,
        maxMoment: diagrams.maxMoment,
        design: designResult
      });
    } catch (error) {
      console.error('Analysis failed:', error);
      alert('Analysis failed. Please check your inputs.');
    }
  };

  return (
    <div style={styles.container}>
      <div style={styles.gridBg} />

      {/* Header */}
      <header style={styles.header}>
        <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
          <div>
            <h1 style={styles.title}>STRUCTURAL ANALYZER</h1>
            <p style={styles.subtitle}>SLOPE DEFLECTION • BEAM DESIGN • v2.0</p>
          </div>
          <button
            onClick={analyze}
            style={styles.analyzeBtn}
            onMouseEnter={(e) => e.target.style.transform = 'scale(1.05)'}
            onMouseLeave={(e) => e.target.style.transform = 'scale(1)'}
          >
            ⚡ ANALYZE
          </button>
        </div>
      </header>

      <div style={{ display: 'flex', position: 'relative' }}>
        {/* Sidebar */}
        <aside style={styles.sidebar}>
          <div style={{ display: 'flex', gap: '0.5rem', borderBottom: '1px solid rgba(6, 182, 212, 0.3)', marginBottom: '1.5rem' }}>
            {['nodes', 'loads', 'design'].map((tab) => (
              <button
                key={tab}
                onClick={() => setActiveTab(tab)}
                style={{
                  ...styles.tab,
                  ...(activeTab === tab ? styles.tabActive : {})
                }}
              >
                {tab}
              </button>
            ))}
          </div>

          {/* Global Parameters */}
          <section style={{ marginBottom: '1.5rem' }}>
            <h2 style={styles.sectionTitle}>
              <span style={{ width: '8px', height: '8px', background: '#22d3ee', borderRadius: '50%' }} />
              GEOMETRY
            </h2>
            <div style={{ display: 'flex', flexDirection: 'column', gap: '1rem' }}>
              <div>
                <label style={styles.label}>Young's Modulus (GPa)</label>
                <input
                  type="number"
                  value={youngModulus}
                  onChange={(e) => setYoungModulus(parseFloat(e.target.value) || 200)}
                  style={styles.input}
                />
              </div>
              <div>
                <label style={styles.label}>Moment of Inertia</label>
                <input
                  type="number"
                  value={momentInertia}
                  onChange={(e) => setMomentInertia(parseFloat(e.target.value) || 1)}
                  style={styles.input}
                />
              </div>
            </div>
          </section>

          {/* Nodes Tab */}
          {activeTab === 'nodes' && (
            <section>
              <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '1rem' }}>
                <h2 style={{ ...styles.sectionTitle, marginBottom: 0, borderBottom: 'none' }}>SUPPORTS</h2>
                <button onClick={addNode} style={styles.button}>+ ADD</button>
              </div>
              <div style={{ display: 'flex', flexDirection: 'column', gap: '0.75rem', maxHeight: '400px', overflowY: 'auto' }}>
                {nodes.map((node, idx) => (
                  <div key={node.id} style={styles.card}>
                    <div style={{ display: 'flex', justifyContent: 'space-between', marginBottom: '0.5rem' }}>
                      <span style={{ fontSize: '0.75rem', color: '#fb923c', fontWeight: 'bold' }}>NODE {idx}</span>
                      {nodes.length > 2 && (
                        <button onClick={() => deleteNode(idx)} style={styles.deleteBtn}>✕</button>
                      )}
                    </div>
                    <div style={{ display: 'flex', flexDirection: 'column', gap: '0.5rem' }}>
                      <div>
                        <label style={styles.label}>Position (m)</label>
                        <input
                          type="number"
                          value={node.position}
                          onChange={(e) => updateNode(idx, 'position', parseFloat(e.target.value) || 0)}
                          style={styles.input}
                        />
                      </div>
                      <div>
                        <label style={styles.label}>Support Type</label>
                        <select
                          value={node.supportType}
                          onChange={(e) => updateNode(idx, 'supportType', e.target.value)}
                          style={styles.select}
                        >
                          <option value="free">Free</option>
                          <option value="pinned">Pinned</option>
                          <option value="roller">Roller</option>
                          <option value="fixed">Fixed</option>
                        </select>
                      </div>
                      {idx < nodes.length - 1 && (
                        <div>
                          <label style={styles.label}>Span I Multiplier</label>
                          <input
                            type="number"
                            value={node.I}
                            onChange={(e) => updateNode(idx, 'I', parseFloat(e.target.value) || 1)}
                            style={styles.input}
                            step="0.1"
                          />
                        </div>
                      )}
                    </div>
                  </div>
                ))}
              </div>
            </section>
          )}

          {/* Loads Tab */}
          {activeTab === 'loads' && (
            <section>
              <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '1rem' }}>
                <h2 style={{ ...styles.sectionTitle, marginBottom: 0, borderBottom: 'none' }}>LOADS</h2>
                <button
                  onClick={() => setLoads([...loads, {
                    id: loads.length,
                    loadType: 'point',
                    magnitude: 10,
                    position: 5
                  }])}
                  style={styles.button}
                >
                  + ADD
                </button>
              </div>
              <div style={{ display: 'flex', flexDirection: 'column', gap: '0.75rem', maxHeight: '400px', overflowY: 'auto' }}>
                {loads.map((load, idx) => (
                  <div key={load.id} style={{ ...styles.card, borderColor: 'rgba(251, 146, 60, 0.2)' }}>
                    <div style={{ display: 'flex', justifyContent: 'space-between', marginBottom: '0.5rem' }}>
                      <span style={{ fontSize: '0.75rem', color: '#fb923c', fontWeight: 'bold' }}>LOAD {idx + 1}</span>
                      <button
                        onClick={() => setLoads(loads.filter((_, i) => i !== idx))}
                        style={styles.deleteBtn}
                      >
                        ✕
                      </button>
                    </div>
                    <div style={{ display: 'flex', flexDirection: 'column', gap: '0.5rem' }}>
                      <select
                        value={load.loadType}
                        onChange={(e) => {
                          const newLoads = [...loads];
                          newLoads[idx].loadType = e.target.value;
                          if (e.target.value === 'udl' || e.target.value === 'vdl') {
                            newLoads[idx].endPosition = (load.position || 0) + 2;
                          }
                          if (e.target.value === 'vdl') {
                            newLoads[idx].endMagnitude = 20;
                          }
                          setLoads(newLoads);
                        }}
                        style={styles.select}
                      >
                        <option value="point">Point Load</option>
                        <option value="udl">UDL</option>
                        <option value="vdl">VDL (Varying)</option>
                      </select>
                      <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.5rem' }}>
                        <div>
                          <label style={styles.label}>Mag (kN{load.loadType !== 'point' ? '/m' : ''})</label>
                          <input
                            type="number"
                            value={load.magnitude}
                            onChange={(e) => {
                              const newLoads = [...loads];
                              newLoads[idx].magnitude = parseFloat(e.target.value) || 0;
                              setLoads(newLoads);
                            }}
                            style={styles.input}
                          />
                        </div>
                        <div>
                          <label style={styles.label}>{load.loadType === 'point' ? 'Pos' : 'Start'} (m)</label>
                          <input
                            type="number"
                            value={load.position}
                            onChange={(e) => {
                              const newLoads = [...loads];
                              newLoads[idx].position = parseFloat(e.target.value) || 0;
                              setLoads(newLoads);
                            }}
                            style={styles.input}
                          />
                        </div>
                      </div>
                      {(load.loadType === 'udl' || load.loadType === 'vdl') && (
                        <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.5rem' }}>
                          <div>
                            <label style={styles.label}>End (m)</label>
                            <input
                              type="number"
                              value={load.endPosition || 0}
                              onChange={(e) => {
                                const newLoads = [...loads];
                                newLoads[idx].endPosition = parseFloat(e.target.value) || 0;
                                setLoads(newLoads);
                              }}
                              style={styles.input}
                            />
                          </div>
                          {load.loadType === 'vdl' && (
                            <div>
                              <label style={styles.label}>End Mag (kN/m)</label>
                              <input
                                type="number"
                                value={load.endMagnitude || 0}
                                onChange={(e) => {
                                  const newLoads = [...loads];
                                  newLoads[idx].endMagnitude = parseFloat(e.target.value) || 0;
                                  setLoads(newLoads);
                                }}
                                style={styles.input}
                              />
                            </div>
                          )}
                        </div>
                      )}
                    </div>
                  </div>
                ))}
              </div>
            </section>
          )}

          {/* Design Tab */}
          {activeTab === 'design' && (
            <section>
              <h2 style={styles.sectionTitle}>DESIGN PARAMS</h2>
              <div style={{ display: 'flex', flexDirection: 'column', gap: '1rem' }}>
                <div>
                  <label style={styles.label}>Material</label>
                  <select
                    value={designParams.material}
                    onChange={(e) => setDesignParams({ ...designParams, material: e.target.value })}
                    style={styles.select}
                  >
                    <option value="concrete">Concrete</option>
                    <option value="steel">Steel</option>
                  </select>
                </div>
                {designParams.material === 'concrete' ? (
                  <>
                    <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.75rem' }}>
                      <div>
                        <label style={styles.label}>fck (MPa)</label>
                        <input
                          type="number"
                          value={designParams.fck}
                          onChange={(e) => setDesignParams({ ...designParams, fck: parseFloat(e.target.value) || 25 })}
                          style={styles.input}
                        />
                      </div>
                      <div>
                        <label style={styles.label}>fy (MPa)</label>
                        <input
                          type="number"
                          value={designParams.fy}
                          onChange={(e) => setDesignParams({ ...designParams, fy: parseFloat(e.target.value) || 415 })}
                          style={styles.input}
                        />
                      </div>
                      <div>
                        <label style={styles.label}>Width (m)</label>
                        <input
                          type="number"
                          value={designParams.beamWidth}
                          onChange={(e) => setDesignParams({ ...designParams, beamWidth: parseFloat(e.target.value) || 0.3 })}
                          style={styles.input}
                        />
                      </div>
                      <div>
                        <label style={styles.label}>Cover (mm)</label>
                        <input
                          type="number"
                          value={designParams.cover}
                          onChange={(e) => setDesignParams({ ...designParams, cover: parseFloat(e.target.value) || 40 })}
                          style={styles.input}
                        />
                      </div>
                      <div>
                        <label style={styles.label}>Bar Ø (mm)</label>
                        <input
                          type="number"
                          value={designParams.barDia}
                          onChange={(e) => setDesignParams({ ...designParams, barDia: parseFloat(e.target.value) || 16 })}
                          style={styles.input}
                        />
                      </div>
                    </div>
                  </>
                ) : (
                  <div>
                    <label style={styles.label}>fy (MPa)</label>
                    <input
                      type="number"
                      value={designParams.fySteelMpa}
                      onChange={(e) => setDesignParams({ ...designParams, fySteelMpa: parseFloat(e.target.value) || 250 })}
                      style={styles.input}
                    />
                  </div>
                )}
              </div>
            </section>
          )}
        </aside>

        {/* Main Content */}
        <main style={styles.mainContent}>
          {results ? (
            <div style={{ display: 'flex', flexDirection: 'column', gap: '2rem' }}>
              {/* Summary Cards */}
              <div style={{ display: 'grid', gridTemplateColumns: 'repeat(3, 1fr)', gap: '1rem' }}>
                <div style={styles.resultCard}>
                  <div style={styles.metricLabel}>Max Moment</div>
                  <div style={styles.metricValue}>{results.maxMoment.toFixed(3)}</div>
                  <div style={styles.metricUnit}>kN·m</div>
                </div>
                <div style={styles.resultCard}>
                  <div style={styles.metricLabel}>Total Reaction</div>
                  <div style={styles.metricValue}>
                    {results.nodes.reduce((sum, n) => sum + Math.abs(n.reaction), 0).toFixed(3)}
                  </div>
                  <div style={styles.metricUnit}>kN</div>
                </div>
                <div style={styles.resultCard}>
                  <div style={styles.metricLabel}>Status</div>
                  <div style={{ fontSize: '1.5rem', fontWeight: 'bold', color: '#10b981' }}>✓ ANALYZED</div>
                  <div style={styles.metricUnit}>Solution Converged</div>
                </div>
              </div>

              {/* Design Results */}
              <div style={{ ...styles.resultCard, background: 'linear-gradient(135deg, rgba(30, 41, 59, 0.4), rgba(30, 41, 59, 0.2))' }}>
                <h3 style={{ ...styles.sectionTitle, color: '#fb923c' }}>
                  <span style={{ width: '8px', height: '8px', background: '#fb923c', borderRadius: '50%' }} />
                  DESIGN OUTPUT
                </h3>
                {designParams.material === 'concrete' ? (
                  <div style={{ display: 'grid', gridTemplateColumns: 'repeat(4, 1fr)', gap: '1rem' }}>
                    <div>
                      <div style={{ fontSize: '0.75rem', color: '#94a3b8' }}>Total Depth</div>
                      <div style={{ fontSize: '1.5rem', fontWeight: 'bold', color: '#fb923c' }}>{results.design.depth}</div>
                      <div style={{ fontSize: '0.75rem', color: '#64748b' }}>mm</div>
                    </div>
                    <div>
                      <div style={{ fontSize: '0.75rem', color: '#94a3b8' }}>Steel Area</div>
                      <div style={{ fontSize: '1.5rem', fontWeight: 'bold', color: '#22d3ee' }}>{results.design.steelArea.toFixed(0)}</div>
                      <div style={{ fontSize: '0.75rem', color: '#64748b' }}>mm²</div>
                    </div>
                    <div>
                      <div style={{ fontSize: '0.75rem', color: '#94a3b8' }}>Reinforcement</div>
                      <div style={{ fontSize: '1.5rem', fontWeight: 'bold', color: '#10b981' }}>{results.design.numBars}×{designParams.barDia}Ø</div>
                      <div style={{ fontSize: '0.75rem', color: '#64748b' }}>bars</div>
                    </div>
                    <div>
                      <div style={{ fontSize: '0.75rem', color: '#94a3b8' }}>Section Type</div>
                      <div style={{ fontSize: '0.875rem', fontWeight: 'bold', color: '#a78bfa', marginTop: '0.5rem' }}>{results.design.sectionType}</div>
                    </div>
                  </div>
                ) : (
                  <div style={{ display: 'grid', gridTemplateColumns: 'repeat(3, 1fr)', gap: '1rem' }}>
                    <div>
                      <div style={{ fontSize: '0.75rem', color: '#94a3b8' }}>Required Z</div>
                      <div style={{ fontSize: '1.5rem', fontWeight: 'bold', color: '#fb923c' }}>{results.design.requiredZ.toFixed(1)}</div>
                      <div style={{ fontSize: '0.75rem', color: '#64748b' }}>cm³</div>
                    </div>
                    <div>
                      <div style={{ fontSize: '0.75rem', color: '#94a3b8' }}>Section</div>
                      <div style={{ fontSize: '1.25rem', fontWeight: 'bold', color: '#22d3ee', marginTop: '0.5rem' }}>{results.design.section}</div>
                    </div>
                    <div>
                      <div style={{ fontSize: '0.75rem', color: '#94a3b8' }}>Utilization</div>
                      <div style={{ fontSize: '1.5rem', fontWeight: 'bold', color: '#10b981' }}>{results.design.utilization.toFixed(1)}%</div>
                      <div style={{ width: '100%', height: '8px', background: '#334155', borderRadius: '4px', marginTop: '0.5rem', overflow: 'hidden' }}>
                        <div style={{
                          height: '100%',
                          width: `${Math.min(results.design.utilization, 100)}%`,
                          background: 'linear-gradient(to right, #10b981, #22d3ee)',
                          transition: 'width 0.5s'
                        }} />
                      </div>
                    </div>
                  </div>
                )}
              </div>

              {/* Shear Force Diagram */}
              <div style={styles.resultCard}>
                <h3 style={{ ...styles.sectionTitle, marginBottom: '1rem' }}>SHEAR FORCE DIAGRAM</h3>
                <ResponsiveContainer width="100%" height={250}>
                  <AreaChart data={results.shearData}>
                    <defs>
                      <linearGradient id="shearGrad" x1="0" y1="0" x2="0" y2="1">
                        <stop offset="0%" stopColor="#06b6d4" stopOpacity={0.8} />
                        <stop offset="100%" stopColor="#06b6d4" stopOpacity={0.1} />
                      </linearGradient>
                    </defs>
                    <CartesianGrid strokeDasharray="3 3" stroke="#334155" opacity={0.3} />
                    <XAxis dataKey="x" stroke="#64748b" tick={{ fill: '#94a3b8', fontSize: 12 }} />
                    <YAxis stroke="#64748b" tick={{ fill: '#94a3b8', fontSize: 12 }} />
                    <Tooltip contentStyle={{ background: '#1e293b', border: '1px solid #06b6d4', borderRadius: '8px' }} />
                    <Area type="monotone" dataKey="value" stroke="#06b6d4" strokeWidth={2} fill="url(#shearGrad)" />
                  </AreaChart>
                </ResponsiveContainer>
              </div>

              {/* Bending Moment Diagram */}
              <div style={styles.resultCard}>
                <h3 style={{ ...styles.sectionTitle, color: '#fb923c', marginBottom: '1rem' }}>
                  <span style={{ width: '8px', height: '8px', background: '#fb923c', borderRadius: '50%' }} />
                  BENDING MOMENT DIAGRAM
                </h3>
                <ResponsiveContainer width="100%" height={250}>
                  <AreaChart data={results.momentData}>
                    <defs>
                      <linearGradient id="momentGrad" x1="0" y1="0" x2="0" y2="1">
                        <stop offset="0%" stopColor="#fb923c" stopOpacity={0.8} />
                        <stop offset="100%" stopColor="#fb923c" stopOpacity={0.1} />
                      </linearGradient>
                    </defs>
                    <CartesianGrid strokeDasharray="3 3" stroke="#334155" opacity={0.3} />
                    <XAxis dataKey="x" stroke="#64748b" tick={{ fill: '#94a3b8', fontSize: 12 }} />
                    <YAxis stroke="#64748b" tick={{ fill: '#94a3b8', fontSize: 12 }} />
                    <Tooltip contentStyle={{ background: '#1e293b', border: '1px solid #fb923c', borderRadius: '8px' }} />
                    <Area type="monotone" dataKey="value" stroke="#fb923c" strokeWidth={2} fill="url(#momentGrad)" />
                  </AreaChart>
                </ResponsiveContainer>
              </div>

              {/* Support End Moments */}
              <div style={styles.resultCard}>
                <h3 style={{ ...styles.sectionTitle, marginBottom: '1rem' }}>SUPPORT END MOMENTS</h3>
                <div style={{ overflowX: 'auto' }}>
                  <table style={{ width: '100%', fontSize: '0.875rem', borderCollapse: 'collapse' }}>
                    <thead>
                      <tr style={{ borderBottom: '2px solid rgba(6, 182, 212, 0.5)' }}>
                        <th style={{ padding: '0.75rem', textAlign: 'left', color: '#22d3ee', fontWeight: 'bold' }}>Support</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#22d3ee', fontWeight: 'bold' }}>Position (m)</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#22d3ee', fontWeight: 'bold' }}>Type</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#fb923c', fontWeight: 'bold' }}>M_left (kN·m)</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#fb923c', fontWeight: 'bold' }}>M_right (kN·m)</th>
                      </tr>
                    </thead>
                    <tbody style={{ fontFamily: 'monospace' }}>
                      {(() => {
                        const analyzer = new StructuralAnalyzer([...nodes], youngModulus, momentInertia, loads);
                        analyzer.solve();
                        
                        return analyzer.nodes.map((node, idx) => {
                          // Find moment from left span (span ending at this node)
                          const leftSpan = analyzer.elements.find(e => e.endNode.id === node.id);
                          const momentFromLeft = leftSpan ? leftSpan.momentEnd : null;
                          
                          // Find moment from right span (span starting at this node)
                          const rightSpan = analyzer.elements.find(e => e.startNode.id === node.id);
                          const momentFromRight = rightSpan ? rightSpan.momentStart : null;
                          
                          return (
                            <tr key={node.id} style={{ borderBottom: '1px solid rgba(100, 116, 139, 0.3)' }}>
                              <td style={{ padding: '0.75rem', color: '#fbbf24', fontWeight: 'bold' }}>Node {idx}</td>
                              <td style={{ padding: '0.75rem', textAlign: 'right', color: '#94a3b8' }}>{node.position.toFixed(3)}</td>
                              <td style={{ padding: '0.75rem', textAlign: 'right', color: '#94a3b8', textTransform: 'capitalize' }}>{node.supportType}</td>
                              <td style={{ padding: '0.75rem', textAlign: 'right', color: '#fb923c', fontWeight: 'bold' }}>
                                {momentFromLeft !== null ? momentFromLeft.toFixed(3) : '-'}
                              </td>
                              <td style={{ padding: '0.75rem', textAlign: 'right', color: '#fb923c', fontWeight: 'bold' }}>
                                {momentFromRight !== null ? momentFromRight.toFixed(3) : '-'}
                              </td>
                            </tr>
                          );
                        });
                      })()}
                    </tbody>
                  </table>
                </div>
                <div style={{ marginTop: '1rem', padding: '0.75rem', background: 'rgba(6, 182, 212, 0.1)', borderRadius: '0.5rem', fontSize: '0.75rem', color: '#94a3b8' }}>
                  💡 M_left = moment from span on the left side of support | M_right = moment from span on the right side of support
                </div>
              </div>

              {/* Span Details */}
              <div style={styles.resultCard}>
                <h3 style={{ ...styles.sectionTitle, marginBottom: '1rem' }}>SPAN DETAILS</h3>
                <div style={{ overflowX: 'auto' }}>
                  <table style={{ width: '100%', fontSize: '0.875rem', borderCollapse: 'collapse' }}>
                    <thead>
                      <tr style={{ borderBottom: '2px solid rgba(6, 182, 212, 0.5)' }}>
                        <th style={{ padding: '0.75rem', textAlign: 'left', color: '#22d3ee', fontWeight: 'bold' }}>Span</th>
                        <th style={{ padding: '0.75rem', textAlign: 'center', color: '#22d3ee', fontWeight: 'bold' }}>Nodes</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#22d3ee', fontWeight: 'bold' }}>Length (m)</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#fb923c', fontWeight: 'bold' }}>M_start (kN·m)</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#fb923c', fontWeight: 'bold' }}>M_end (kN·m)</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#06b6d4', fontWeight: 'bold' }}>V_start (kN)</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#06b6d4', fontWeight: 'bold' }}>V_end (kN)</th>
                      </tr>
                    </thead>
                    <tbody style={{ fontFamily: 'monospace' }}>
                      {(() => {
                        const analyzer = new StructuralAnalyzer([...nodes], youngModulus, momentInertia, loads);
                        analyzer.solve();
                        
                        return analyzer.elements.map((elem, idx) => (
                          <tr key={idx} style={{ borderBottom: '1px solid rgba(100, 116, 139, 0.3)' }}>
                            <td style={{ padding: '0.75rem', color: '#fbbf24', fontWeight: 'bold' }}>Span {idx + 1}</td>
                            <td style={{ padding: '0.75rem', textAlign: 'center', color: '#94a3b8' }}>
                              {elem.startNode.id} → {elem.endNode.id}
                            </td>
                            <td style={{ padding: '0.75rem', textAlign: 'right', color: '#94a3b8' }}>{elem.length.toFixed(3)}</td>
                            <td style={{ padding: '0.75rem', textAlign: 'right', color: '#fb923c', fontWeight: 'bold' }}>
                              {elem.momentStart.toFixed(3)}
                            </td>
                            <td style={{ padding: '0.75rem', textAlign: 'right', color: '#fb923c', fontWeight: 'bold' }}>
                              {elem.momentEnd.toFixed(3)}
                            </td>
                            <td style={{ padding: '0.75rem', textAlign: 'right', color: '#06b6d4' }}>
                              {elem.shearStart.toFixed(3)}
                            </td>
                            <td style={{ padding: '0.75rem', textAlign: 'right', color: '#06b6d4' }}>
                              {elem.shearEnd.toFixed(3)}
                            </td>
                          </tr>
                        ));
                      })()}
                    </tbody>
                  </table>
                </div>
              </div>

              {/* Support Reactions & Rotations */}
              <div style={styles.resultCard}>
                <h3 style={{ ...styles.sectionTitle, marginBottom: '1rem' }}>SUPPORT REACTIONS & ROTATIONS</h3>
                <div style={{ overflowX: 'auto' }}>
                  <table style={{ width: '100%', fontSize: '0.875rem', borderCollapse: 'collapse' }}>
                    <thead>
                      <tr style={{ borderBottom: '2px solid rgba(6, 182, 212, 0.5)' }}>
                        <th style={{ padding: '0.75rem', textAlign: 'left', color: '#22d3ee', fontWeight: 'bold' }}>Node</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#22d3ee', fontWeight: 'bold' }}>Position (m)</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#22d3ee', fontWeight: 'bold' }}>Support Type</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#10b981', fontWeight: 'bold' }}>Reaction (kN)</th>
                        <th style={{ padding: '0.75rem', textAlign: 'right', color: '#a78bfa', fontWeight: 'bold' }}>Rotation (rad)</th>
                      </tr>
                    </thead>
                    <tbody style={{ fontFamily: 'monospace' }}>
                      {results.nodes.map((node, idx) => (
                        <tr key={node.id} style={{ borderBottom: '1px solid rgba(100, 116, 139, 0.3)' }}>
                          <td style={{ padding: '0.75rem', color: '#fbbf24', fontWeight: 'bold' }}>{idx}</td>
                          <td style={{ padding: '0.75rem', textAlign: 'right', color: '#94a3b8' }}>{node.position.toFixed(3)}</td>
                          <td style={{ padding: '0.75rem', textAlign: 'right', color: '#94a3b8', textTransform: 'capitalize' }}>{node.supportType}</td>
                          <td style={{ padding: '0.75rem', textAlign: 'right', color: '#10b981', fontWeight: 'bold' }}>
                            {node.supportType !== 'free' ? node.reaction.toFixed(3) : '-'}
                          </td>
                          <td style={{ padding: '0.75rem', textAlign: 'right', color: '#a78bfa' }}>
                            {(node.rotation || 0).toExponential(3)}
                          </td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
              </div>

              {/* Critical Values */}
              <div style={{ display: 'grid', gridTemplateColumns: 'repeat(3, 1fr)', gap: '1rem' }}>
                <div style={{ ...styles.resultCard, background: 'linear-gradient(135deg, rgba(251, 146, 60, 0.3), rgba(251, 146, 60, 0.1))' }}>
                  <h3 style={{ ...styles.sectionTitle, color: '#fb923c', marginBottom: '1rem' }}>
                    <span style={{ width: '8px', height: '8px', background: '#fb923c', borderRadius: '50%' }} />
                    MAX MOMENT
                  </h3>
                  {(() => {
                    const maxMomentData = results.momentData.reduce((max, curr) => 
                      Math.abs(curr.value) > Math.abs(max.value) ? curr : max
                    , results.momentData[0]);
                    return (
                      <>
                        <div style={{ fontSize: '2rem', fontWeight: 'bold', color: '#fb923c', marginBottom: '0.5rem' }}>
                          {maxMomentData.value.toFixed(3)}
                        </div>
                        <div style={{ fontSize: '0.875rem', color: '#94a3b8' }}>kN·m</div>
                        <div style={{ fontSize: '0.75rem', color: '#64748b', marginTop: '0.5rem' }}>
                          @ x = {maxMomentData.x.toFixed(3)} m
                        </div>
                      </>
                    );
                  })()}
                </div>

                <div style={{ ...styles.resultCard, background: 'linear-gradient(135deg, rgba(6, 182, 212, 0.3), rgba(6, 182, 212, 0.1))' }}>
                  <h3 style={{ ...styles.sectionTitle, color: '#06b6d4', marginBottom: '1rem' }}>
                    <span style={{ width: '8px', height: '8px', background: '#06b6d4', borderRadius: '50%' }} />
                    MAX SHEAR
                  </h3>
                  {(() => {
                    const maxShearData = results.shearData.reduce((max, curr) => 
                      Math.abs(curr.value) > Math.abs(max.value) ? curr : max
                    , results.shearData[0]);
                    return (
                      <>
                        <div style={{ fontSize: '2rem', fontWeight: 'bold', color: '#06b6d4', marginBottom: '0.5rem' }}>
                          {maxShearData.value.toFixed(3)}
                        </div>
                        <div style={{ fontSize: '0.875rem', color: '#94a3b8' }}>kN</div>
                        <div style={{ fontSize: '0.75rem', color: '#64748b', marginTop: '0.5rem' }}>
                          @ x = {maxShearData.x.toFixed(3)} m
                        </div>
                      </>
                    );
                  })()}
                </div>

                <div style={{ ...styles.resultCard, background: 'linear-gradient(135deg, rgba(16, 185, 129, 0.3), rgba(16, 185, 129, 0.1))' }}>
                  <h3 style={{ ...styles.sectionTitle, color: '#10b981', marginBottom: '1rem' }}>
                    <span style={{ width: '8px', height: '8px', background: '#10b981', borderRadius: '50%' }} />
                    TOTAL REACTION
                  </h3>
                  <div style={{ fontSize: '2rem', fontWeight: 'bold', color: '#10b981', marginBottom: '0.5rem' }}>
                    {results.nodes.filter(n => n.supportType !== 'free').reduce((sum, n) => sum + Math.abs(n.reaction), 0).toFixed(3)}
                  </div>
                  <div style={{ fontSize: '0.875rem', color: '#94a3b8' }}>kN</div>
                  <div style={{ fontSize: '0.75rem', color: '#64748b', marginTop: '0.5rem' }}>
                    {results.nodes.filter(n => n.supportType !== 'free').length} supports
                  </div>
                </div>
              </div>

              {/* Support Reactions */}
              <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '1.5rem' }}>
                <div style={styles.resultCard}>
                  <h3 style={{ ...styles.sectionTitle, marginBottom: '1rem' }}>SUPPORT REACTIONS</h3>
                  <div style={{ display: 'flex', flexDirection: 'column', gap: '0.5rem' }}>
                    {results.nodes.filter(n => n.supportType !== 'free').map((node) => (
                      <div key={node.id} style={{ display: 'flex', justifyContent: 'space-between', padding: '0.5rem', background: 'rgba(30, 41, 59, 0.3)', borderRadius: '0.25rem' }}>
                        <span style={{ fontSize: '0.875rem', color: '#94a3b8' }}>Node {node.id} ({node.position.toFixed(2)}m)</span>
                        <span style={{ fontSize: '1.125rem', fontWeight: 'bold', color: '#fb923c' }}>{node.reaction.toFixed(3)} kN</span>
                      </div>
                    ))}
                  </div>
                </div>
                <div style={styles.resultCard}>
                  <h3 style={{ ...styles.sectionTitle, color: '#fb923c', marginBottom: '1rem' }}>
                    <span style={{ width: '8px', height: '8px', background: '#fb923c', borderRadius: '50%' }} />
                    ANALYSIS INFO
                  </h3>
                  <div style={{ display: 'flex', flexDirection: 'column', gap: '0.75rem', fontSize: '0.875rem' }}>
                    <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                      <span style={{ color: '#94a3b8' }}>Method:</span>
                      <span style={{ color: '#22d3ee', fontFamily: 'monospace' }}>Slope-Deflection</span>
                    </div>
                    <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                      <span style={{ color: '#94a3b8' }}>Nodes:</span>
                      <span style={{ color: '#22d3ee', fontFamily: 'monospace' }}>{nodes.length}</span>
                    </div>
                    <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                      <span style={{ color: '#94a3b8' }}>Loads:</span>
                      <span style={{ color: '#22d3ee', fontFamily: 'monospace' }}>{loads.length}</span>
                    </div>
                    <div style={{ display: 'flex', justifyContent: 'space-between' }}>
                      <span style={{ color: '#94a3b8' }}>Material:</span>
                      <span style={{ color: '#22d3ee', fontFamily: 'monospace', textTransform: 'uppercase' }}>{designParams.material}</span>
                    </div>
                  </div>
                </div>
              </div>
            </div>
          ) : (
            <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'center', height: '400px' }}>
              <div style={{ textAlign: 'center' }}>
                <div style={{
                  width: '96px',
                  height: '96px',
                  margin: '0 auto',
                  border: '4px solid rgba(6, 182, 212, 0.3)',
                  borderTop: '4px solid #22d3ee',
                  borderRadius: '50%',
                  animation: 'spin 1s linear infinite'
                }} />
                <p style={{ color: '#94a3b8', fontSize: '1.125rem', letterSpacing: '0.05em', marginTop: '1rem' }}>
                  Configure parameters and click ANALYZE
                </p>
              </div>
            </div>
          )}
        </main>
      </div>

      <style>{`
        @keyframes spin {
          0% { transform: rotate(0deg); }
          100% { transform: rotate(360deg); }
        }
        input:focus, select:focus {
          border-color: #22d3ee !important;
        }
        button:hover {
          opacity: 0.9;
        }
      `}</style>
    </div>
  );
}
