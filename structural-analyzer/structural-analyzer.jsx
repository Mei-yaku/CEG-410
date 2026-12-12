import React, { useState, useEffect } from 'react';
import { LineChart, Line, XAxis, YAxis, CartesianGrid, Tooltip, Legend, Area, AreaChart, ResponsiveContainer } from 'recharts';

// ============================================================================
// STRUCTURAL ANALYSIS ENGINE
// ============================================================================

class StructuralAnalyzer {
  constructor(nodes, E, I, loads) {
    this.nodes = nodes.sort((a, b) => a.position - b.position);
    this.E = E * 1e9; // Convert GPa to Pa
    this.I = I * 1e-6; // Convert to m^4
    this.loads = loads;
    this.elements = [];
    
    for (let i = 0; i < this.nodes.length - 1; i++) {
      this.elements.push({
        startNode: this.nodes[i],
        endNode: this.nodes[i + 1],
        length: this.nodes[i + 1].position - this.nodes[i].position,
        stiffness: this.E * this.I,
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
// REACT COMPONENT
// ============================================================================

export default function App() {
  const [totalLength, setTotalLength] = useState(10);
  const [youngModulus, setYoungModulus] = useState(200);
  const [momentInertia, setMomentInertia] = useState(1);
  const [numNodes, setNumNodes] = useState(3);
  const [nodes, setNodes] = useState([
    { id: 0, position: 0, supportType: 'pinned', rotation: 0, reaction: 0 },
    { id: 1, position: 5, supportType: 'roller', rotation: 0, reaction: 0 },
    { id: 2, position: 10, supportType: 'pinned', rotation: 0, reaction: 0 }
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
  const [sidebarOpen, setSidebarOpen] = useState(true);
  const [activeTab, setActiveTab] = useState('nodes');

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

  useEffect(() => {
    const spacing = totalLength / (numNodes - 1);
    const newNodes = Array.from({ length: numNodes }, (_, i) => ({
      id: i,
      position: Math.min(i * spacing, totalLength),
      supportType: i === 0 || i === numNodes - 1 ? 'pinned' : 'roller',
      rotation: 0,
      reaction: 0
    }));
    setNodes(newNodes);
  }, [numNodes, totalLength]);

  return (
    <div className="min-h-screen bg-gradient-to-br from-slate-900 via-slate-800 to-slate-900 text-slate-100 font-mono">
      {/* Animated Grid Background */}
      <div className="fixed inset-0 opacity-10 pointer-events-none">
        <div className="absolute inset-0" style={{
          backgroundImage: `
            linear-gradient(to right, cyan 1px, transparent 1px),
            linear-gradient(to bottom, cyan 1px, transparent 1px)
          `,
          backgroundSize: '40px 40px'
        }} />
      </div>

      {/* Header */}
      <header className="relative border-b border-cyan-500/30 bg-slate-900/50 backdrop-blur-sm">
        <div className="px-6 py-4">
          <div className="flex items-center justify-between">
            <div>
              <h1 className="text-3xl font-bold bg-gradient-to-r from-cyan-400 to-orange-400 bg-clip-text text-transparent tracking-tight">
                STRUCTURAL ANALYZER
              </h1>
              <p className="text-xs text-cyan-400/60 mt-1 tracking-widest">
                SLOPE DEFLECTION • BEAM DESIGN • v2.0
              </p>
            </div>
            <button
              onClick={analyze}
              className="px-8 py-3 bg-gradient-to-r from-cyan-500 to-orange-500 hover:from-cyan-400 hover:to-orange-400 text-slate-900 font-bold rounded-lg transition-all duration-300 transform hover:scale-105 hover:shadow-lg hover:shadow-cyan-500/50 uppercase tracking-wider text-sm"
            >
              ⚡ Analyze
            </button>
          </div>
        </div>
      </header>

      <div className="flex relative">
        {/* Sidebar */}
        <aside className={`${sidebarOpen ? 'w-96' : 'w-0'} transition-all duration-300 overflow-hidden border-r border-cyan-500/30 bg-slate-900/30 backdrop-blur-sm`}>
          <div className="p-6 space-y-6">
            {/* Global Parameters */}
            <section className="space-y-4">
              <h2 className="text-cyan-400 text-sm font-bold tracking-widest flex items-center gap-2 border-b border-cyan-500/30 pb-2">
                <span className="w-2 h-2 bg-cyan-400 rounded-full animate-pulse" />
                GEOMETRY
              </h2>
              <div className="space-y-3">
                <div>
                  <label className="text-xs text-slate-400 uppercase tracking-wide">Span Length (m)</label>
                  <input
                    type="number"
                    value={totalLength}
                    onChange={(e) => setTotalLength(parseFloat(e.target.value) || 10)}
                    className="w-full mt-1 px-3 py-2 bg-slate-800/50 border border-cyan-500/30 rounded focus:border-cyan-400 focus:ring-1 focus:ring-cyan-400 outline-none transition-colors"
                  />
                </div>
                <div>
                  <label className="text-xs text-slate-400 uppercase tracking-wide">Young's Modulus (GPa)</label>
                  <input
                    type="number"
                    value={youngModulus}
                    onChange={(e) => setYoungModulus(parseFloat(e.target.value) || 200)}
                    className="w-full mt-1 px-3 py-2 bg-slate-800/50 border border-cyan-500/30 rounded focus:border-cyan-400 focus:ring-1 focus:ring-cyan-400 outline-none transition-colors"
                  />
                </div>
                <div>
                  <label className="text-xs text-slate-400 uppercase tracking-wide">Moment of Inertia</label>
                  <input
                    type="number"
                    value={momentInertia}
                    onChange={(e) => setMomentInertia(parseFloat(e.target.value) || 1)}
                    className="w-full mt-1 px-3 py-2 bg-slate-800/50 border border-cyan-500/30 rounded focus:border-cyan-400 focus:ring-1 focus:ring-cyan-400 outline-none transition-colors"
                  />
                </div>
              </div>
            </section>

            {/* Tabs */}
            <div className="flex gap-2 border-b border-cyan-500/30">
              {['nodes', 'loads', 'design'].map((tab) => (
                <button
                  key={tab}
                  onClick={() => setActiveTab(tab)}
                  className={`px-4 py-2 text-xs uppercase tracking-wider transition-all ${
                    activeTab === tab
                      ? 'bg-cyan-500/20 text-cyan-400 border-b-2 border-cyan-400'
                      : 'text-slate-500 hover:text-slate-300'
                  }`}
                >
                  {tab}
                </button>
              ))}
            </div>

            {/* Nodes Tab */}
            {activeTab === 'nodes' && (
              <section className="space-y-4">
                <div className="flex items-center justify-between">
                  <h2 className="text-cyan-400 text-sm font-bold tracking-widest">SUPPORTS</h2>
                  <input
                    type="number"
                    min="2"
                    max="10"
                    value={numNodes}
                    onChange={(e) => setNumNodes(parseInt(e.target.value) || 2)}
                    className="w-20 px-2 py-1 bg-slate-800/50 border border-cyan-500/30 rounded text-sm"
                  />
                </div>
                <div className="space-y-3 max-h-96 overflow-y-auto pr-2 custom-scrollbar">
                  {nodes.map((node, idx) => (
                    <div key={node.id} className="p-3 bg-slate-800/30 border border-cyan-500/20 rounded space-y-2">
                      <div className="flex items-center justify-between">
                        <span className="text-xs text-orange-400 font-bold">NODE {idx}</span>
                        <span className="text-xs text-slate-500">{node.position.toFixed(2)}m</span>
                      </div>
                      <select
                        value={node.supportType}
                        onChange={(e) => {
                          const newNodes = [...nodes];
                          newNodes[idx].supportType = e.target.value;
                          setNodes(newNodes);
                        }}
                        className="w-full px-2 py-1 bg-slate-800/50 border border-cyan-500/30 rounded text-sm"
                      >
                        <option value="free">Free</option>
                        <option value="pinned">Pinned</option>
                        <option value="roller">Roller</option>
                        <option value="fixed">Fixed</option>
                      </select>
                    </div>
                  ))}
                </div>
              </section>
            )}

            {/* Loads Tab */}
            {activeTab === 'loads' && (
              <section className="space-y-4">
                <div className="flex items-center justify-between">
                  <h2 className="text-cyan-400 text-sm font-bold tracking-widest">LOADS</h2>
                  <button
                    onClick={() => setLoads([...loads, {
                      id: loads.length,
                      loadType: 'point',
                      magnitude: 10,
                      position: totalLength / 2
                    }])}
                    className="px-3 py-1 bg-orange-500/20 text-orange-400 border border-orange-500/50 rounded text-xs hover:bg-orange-500/30 transition-colors"
                  >
                    + ADD
                  </button>
                </div>
                <div className="space-y-3 max-h-96 overflow-y-auto pr-2 custom-scrollbar">
                  {loads.map((load, idx) => (
                    <div key={load.id} className="p-3 bg-slate-800/30 border border-orange-500/20 rounded space-y-2">
                      <div className="flex items-center justify-between">
                        <span className="text-xs text-orange-400 font-bold">LOAD {idx + 1}</span>
                        <button
                          onClick={() => setLoads(loads.filter((_, i) => i !== idx))}
                          className="text-xs text-red-400 hover:text-red-300"
                        >
                          ✕
                        </button>
                      </div>
                      <select
                        value={load.loadType}
                        onChange={(e) => {
                          const newLoads = [...loads];
                          newLoads[idx].loadType = e.target.value;
                          if (e.target.value === 'udl' || e.target.value === 'vdl') {
                            newLoads[idx].endPosition = Math.min(load.position + 2, totalLength);
                          }
                          if (e.target.value === 'vdl') {
                            newLoads[idx].endMagnitude = 20;
                          }
                          setLoads(newLoads);
                        }}
                        className="w-full px-2 py-1 bg-slate-800/50 border border-orange-500/30 rounded text-sm"
                      >
                        <option value="point">Point Load</option>
                        <option value="udl">UDL</option>
                        <option value="vdl">VDL (Varying)</option>
                      </select>
                      <div className="grid grid-cols-2 gap-2">
                        <div>
                          <label className="text-xs text-slate-400">Mag (kN{load.loadType !== 'point' ? '/m' : ''})</label>
                          <input
                            type="number"
                            value={load.magnitude}
                            onChange={(e) => {
                              const newLoads = [...loads];
                              newLoads[idx].magnitude = parseFloat(e.target.value) || 0;
                              setLoads(newLoads);
                            }}
                            className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-orange-500/30 rounded text-sm"
                          />
                        </div>
                        <div>
                          <label className="text-xs text-slate-400">{load.loadType === 'point' ? 'Pos' : 'Start'} (m)</label>
                          <input
                            type="number"
                            value={load.position}
                            onChange={(e) => {
                              const newLoads = [...loads];
                              newLoads[idx].position = parseFloat(e.target.value) || 0;
                              setLoads(newLoads);
                            }}
                            className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-orange-500/30 rounded text-sm"
                          />
                        </div>
                      </div>
                      {(load.loadType === 'udl' || load.loadType === 'vdl') && (
                        <div className="grid grid-cols-2 gap-2">
                          <div>
                            <label className="text-xs text-slate-400">End (m)</label>
                            <input
                              type="number"
                              value={load.endPosition || 0}
                              onChange={(e) => {
                                const newLoads = [...loads];
                                newLoads[idx].endPosition = parseFloat(e.target.value) || 0;
                                setLoads(newLoads);
                              }}
                              className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-orange-500/30 rounded text-sm"
                            />
                          </div>
                          {load.loadType === 'vdl' && (
                            <div>
                              <label className="text-xs text-slate-400">End Mag (kN/m)</label>
                              <input
                                type="number"
                                value={load.endMagnitude || 0}
                                onChange={(e) => {
                                  const newLoads = [...loads];
                                  newLoads[idx].endMagnitude = parseFloat(e.target.value) || 0;
                                  setLoads(newLoads);
                                }}
                                className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-orange-500/30 rounded text-sm"
                              />
                            </div>
                          )}
                        </div>
                      )}
                    </div>
                  ))}
                </div>
              </section>
            )}

            {/* Design Tab */}
            {activeTab === 'design' && (
              <section className="space-y-4">
                <h2 className="text-cyan-400 text-sm font-bold tracking-widest">DESIGN PARAMS</h2>
                <div>
                  <label className="text-xs text-slate-400 uppercase tracking-wide">Material</label>
                  <select
                    value={designParams.material}
                    onChange={(e) => setDesignParams({ ...designParams, material: e.target.value })}
                    className="w-full mt-1 px-3 py-2 bg-slate-800/50 border border-cyan-500/30 rounded"
                  >
                    <option value="concrete">Concrete</option>
                    <option value="steel">Steel</option>
                  </select>
                </div>
                {designParams.material === 'concrete' ? (
                  <>
                    <div className="grid grid-cols-2 gap-3">
                      <div>
                        <label className="text-xs text-slate-400">fck (MPa)</label>
                        <input
                          type="number"
                          value={designParams.fck}
                          onChange={(e) => setDesignParams({ ...designParams, fck: parseFloat(e.target.value) || 25 })}
                          className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-cyan-500/30 rounded text-sm"
                        />
                      </div>
                      <div>
                        <label className="text-xs text-slate-400">fy (MPa)</label>
                        <input
                          type="number"
                          value={designParams.fy}
                          onChange={(e) => setDesignParams({ ...designParams, fy: parseFloat(e.target.value) || 415 })}
                          className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-cyan-500/30 rounded text-sm"
                        />
                      </div>
                      <div>
                        <label className="text-xs text-slate-400">Width (m)</label>
                        <input
                          type="number"
                          value={designParams.beamWidth}
                          onChange={(e) => setDesignParams({ ...designParams, beamWidth: parseFloat(e.target.value) || 0.3 })}
                          className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-cyan-500/30 rounded text-sm"
                        />
                      </div>
                      <div>
                        <label className="text-xs text-slate-400">Cover (mm)</label>
                        <input
                          type="number"
                          value={designParams.cover}
                          onChange={(e) => setDesignParams({ ...designParams, cover: parseFloat(e.target.value) || 40 })}
                          className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-cyan-500/30 rounded text-sm"
                        />
                      </div>
                      <div>
                        <label className="text-xs text-slate-400">Bar Ø (mm)</label>
                        <input
                          type="number"
                          value={designParams.barDia}
                          onChange={(e) => setDesignParams({ ...designParams, barDia: parseFloat(e.target.value) || 16 })}
                          className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-cyan-500/30 rounded text-sm"
                        />
                      </div>
                    </div>
                  </>
                ) : (
                  <div>
                    <label className="text-xs text-slate-400">fy (MPa)</label>
                    <input
                      type="number"
                      value={designParams.fySteelMpa}
                      onChange={(e) => setDesignParams({ ...designParams, fySteelMpa: parseFloat(e.target.value) || 250 })}
                      className="w-full mt-1 px-2 py-1 bg-slate-800/50 border border-cyan-500/30 rounded text-sm"
                    />
                  </div>
                )}
              </section>
            )}
          </div>
        </aside>

        {/* Sidebar Toggle */}
        <button
          onClick={() => setSidebarOpen(!sidebarOpen)}
          className="absolute left-0 top-4 z-10 px-2 py-6 bg-slate-800/50 border-r border-cyan-500/30 hover:bg-slate-700/50 transition-colors text-cyan-400"
          style={{ left: sidebarOpen ? '384px' : '0' }}
        >
          {sidebarOpen ? '◀' : '▶'}
        </button>

        {/* Main Content */}
        <main className="flex-1 p-8 space-y-8">
          {results ? (
            <>
              {/* Results Header */}
              <section className="grid grid-cols-3 gap-4">
                <div className="p-6 bg-slate-800/30 border border-cyan-500/30 rounded-lg backdrop-blur-sm">
                  <div className="text-xs text-cyan-400 uppercase tracking-widest mb-2">Max Moment</div>
                  <div className="text-3xl font-bold text-orange-400">{results.maxMoment.toFixed(3)}</div>
                  <div className="text-xs text-slate-500 mt-1">kN·m</div>
                </div>
                <div className="p-6 bg-slate-800/30 border border-orange-500/30 rounded-lg backdrop-blur-sm">
                  <div className="text-xs text-orange-400 uppercase tracking-widest mb-2">Total Reaction</div>
                  <div className="text-3xl font-bold text-cyan-400">
                    {results.nodes.reduce((sum, n) => sum + Math.abs(n.reaction), 0).toFixed(3)}
                  </div>
                  <div className="text-xs text-slate-500 mt-1">kN</div>
                </div>
                <div className="p-6 bg-slate-800/30 border border-cyan-500/30 rounded-lg backdrop-blur-sm">
                  <div className="text-xs text-cyan-400 uppercase tracking-widest mb-2">Status</div>
                  <div className="text-2xl font-bold text-green-400">✓ ANALYZED</div>
                  <div className="text-xs text-slate-500 mt-1">Solution Converged</div>
                </div>
              </section>

              {/* Design Results */}
              <section className="p-6 bg-gradient-to-br from-slate-800/40 to-slate-800/20 border border-orange-500/30 rounded-lg backdrop-blur-sm">
                <h3 className="text-orange-400 text-sm font-bold tracking-widest mb-4 flex items-center gap-2">
                  <span className="w-2 h-2 bg-orange-400 rounded-full animate-pulse" />
                  DESIGN OUTPUT
                </h3>
                {designParams.material === 'concrete' ? (
                  <div className="grid grid-cols-4 gap-4">
                    <div>
                      <div className="text-xs text-slate-400">Total Depth</div>
                      <div className="text-2xl font-bold text-orange-400">{results.design.depth}</div>
                      <div className="text-xs text-slate-500">mm</div>
                    </div>
                    <div>
                      <div className="text-xs text-slate-400">Steel Area</div>
                      <div className="text-2xl font-bold text-cyan-400">{results.design.steelArea.toFixed(0)}</div>
                      <div className="text-xs text-slate-500">mm²</div>
                    </div>
                    <div>
                      <div className="text-xs text-slate-400">Reinforcement</div>
                      <div className="text-2xl font-bold text-green-400">{results.design.numBars}×{designParams.barDia}Ø</div>
                      <div className="text-xs text-slate-500">bars</div>
                    </div>
                    <div>
                      <div className="text-xs text-slate-400">Section Type</div>
                      <div className="text-sm font-bold text-purple-400 mt-2">{results.design.sectionType}</div>
                    </div>
                  </div>
                ) : (
                  <div className="grid grid-cols-3 gap-4">
                    <div>
                      <div className="text-xs text-slate-400">Required Z</div>
                      <div className="text-2xl font-bold text-orange-400">{results.design.requiredZ.toFixed(1)}</div>
                      <div className="text-xs text-slate-500">cm³</div>
                    </div>
                    <div>
                      <div className="text-xs text-slate-400">Section</div>
                      <div className="text-xl font-bold text-cyan-400 mt-2">{results.design.section}</div>
                    </div>
                    <div>
                      <div className="text-xs text-slate-400">Utilization</div>
                      <div className="text-2xl font-bold text-green-400">{results.design.utilization.toFixed(1)}%</div>
                      <div className="w-full bg-slate-700 rounded-full h-2 mt-2">
                        <div 
                          className="bg-gradient-to-r from-green-500 to-cyan-500 h-2 rounded-full transition-all duration-500"
                          style={{ width: `${Math.min(results.design.utilization, 100)}%` }}
                        />
                      </div>
                    </div>
                  </div>
                )}
              </section>

              {/* Shear Force Diagram */}
              <section className="p-6 bg-slate-800/20 border border-cyan-500/20 rounded-lg backdrop-blur-sm">
                <h3 className="text-cyan-400 text-sm font-bold tracking-widest mb-4">SHEAR FORCE DIAGRAM</h3>
                <ResponsiveContainer width="100%" height={250}>
                  <AreaChart data={results.shearData}>
                    <defs>
                      <linearGradient id="shearGradient" x1="0" y1="0" x2="0" y2="1">
                        <stop offset="0%" stopColor="#06b6d4" stopOpacity={0.8} />
                        <stop offset="100%" stopColor="#06b6d4" stopOpacity={0.1} />
                      </linearGradient>
                    </defs>
                    <CartesianGrid strokeDasharray="3 3" stroke="#334155" opacity={0.3} />
                    <XAxis 
                      dataKey="x" 
                      stroke="#64748b" 
                      tick={{ fill: '#94a3b8', fontSize: 12 }}
                      label={{ value: 'Position (m)', position: 'insideBottom', offset: -5, fill: '#64748b' }}
                    />
                    <YAxis 
                      stroke="#64748b" 
                      tick={{ fill: '#94a3b8', fontSize: 12 }}
                      label={{ value: 'Shear (kN)', angle: -90, position: 'insideLeft', fill: '#64748b' }}
                    />
                    <Tooltip 
                      contentStyle={{ 
                        backgroundColor: '#1e293b', 
                        border: '1px solid #06b6d4',
                        borderRadius: '8px',
                        fontSize: '12px'
                      }}
                      labelStyle={{ color: '#06b6d4' }}
                    />
                    <Area 
                      type="monotone" 
                      dataKey="value" 
                      stroke="#06b6d4" 
                      strokeWidth={2}
                      fill="url(#shearGradient)" 
                    />
                  </AreaChart>
                </ResponsiveContainer>
              </section>

              {/* Bending Moment Diagram */}
              <section className="p-6 bg-slate-800/20 border border-orange-500/20 rounded-lg backdrop-blur-sm">
                <h3 className="text-orange-400 text-sm font-bold tracking-widest mb-4">BENDING MOMENT DIAGRAM</h3>
                <ResponsiveContainer width="100%" height={250}>
                  <AreaChart data={results.momentData}>
                    <defs>
                      <linearGradient id="momentGradient" x1="0" y1="0" x2="0" y2="1">
                        <stop offset="0%" stopColor="#fb923c" stopOpacity={0.8} />
                        <stop offset="100%" stopColor="#fb923c" stopOpacity={0.1} />
                      </linearGradient>
                    </defs>
                    <CartesianGrid strokeDasharray="3 3" stroke="#334155" opacity={0.3} />
                    <XAxis 
                      dataKey="x" 
                      stroke="#64748b" 
                      tick={{ fill: '#94a3b8', fontSize: 12 }}
                      label={{ value: 'Position (m)', position: 'insideBottom', offset: -5, fill: '#64748b' }}
                    />
                    <YAxis 
                      stroke="#64748b" 
                      tick={{ fill: '#94a3b8', fontSize: 12 }}
                      label={{ value: 'Moment (kN·m)', angle: -90, position: 'insideLeft', fill: '#64748b' }}
                    />
                    <Tooltip 
                      contentStyle={{ 
                        backgroundColor: '#1e293b', 
                        border: '1px solid #fb923c',
                        borderRadius: '8px',
                        fontSize: '12px'
                      }}
                      labelStyle={{ color: '#fb923c' }}
                    />
                    <Area 
                      type="monotone" 
                      dataKey="value" 
                      stroke="#fb923c" 
                      strokeWidth={2}
                      fill="url(#momentGradient)" 
                    />
                  </AreaChart>
                </ResponsiveContainer>
              </section>

              {/* Support Reactions */}
              <section className="grid grid-cols-2 gap-4">
                <div className="p-6 bg-slate-800/20 border border-cyan-500/20 rounded-lg backdrop-blur-sm">
                  <h3 className="text-cyan-400 text-sm font-bold tracking-widest mb-4">SUPPORT REACTIONS</h3>
                  <div className="space-y-2">
                    {results.nodes.filter(n => n.supportType !== 'free').map((node) => (
                      <div key={node.id} className="flex justify-between items-center p-2 bg-slate-800/30 rounded">
                        <span className="text-sm text-slate-400">Node {node.id} ({node.position.toFixed(2)}m)</span>
                        <span className="text-lg font-bold text-orange-400">{node.reaction.toFixed(3)} kN</span>
                      </div>
                    ))}
                  </div>
                </div>
                <div className="p-6 bg-slate-800/20 border border-orange-500/20 rounded-lg backdrop-blur-sm">
                  <h3 className="text-orange-400 text-sm font-bold tracking-widest mb-4">ANALYSIS INFO</h3>
                  <div className="space-y-3 text-sm">
                    <div className="flex justify-between">
                      <span className="text-slate-400">Method:</span>
                      <span className="text-cyan-400 font-mono">Slope-Deflection</span>
                    </div>
                    <div className="flex justify-between">
                      <span className="text-slate-400">Nodes:</span>
                      <span className="text-cyan-400 font-mono">{nodes.length}</span>
                    </div>
                    <div className="flex justify-between">
                      <span className="text-slate-400">Loads:</span>
                      <span className="text-cyan-400 font-mono">{loads.length}</span>
                    </div>
                    <div className="flex justify-between">
                      <span className="text-slate-400">Material:</span>
                      <span className="text-cyan-400 font-mono uppercase">{designParams.material}</span>
                    </div>
                  </div>
                </div>
              </section>
            </>
          ) : (
            <div className="flex items-center justify-center h-96">
              <div className="text-center space-y-4">
                <div className="w-24 h-24 mx-auto border-4 border-cyan-500/30 border-t-cyan-400 rounded-full animate-spin" />
                <p className="text-slate-400 text-lg tracking-wider">Configure parameters and click ANALYZE</p>
              </div>
            </div>
          )}
        </main>
      </div>

      <style>{`
        .custom-scrollbar::-webkit-scrollbar {
          width: 6px;
        }
        .custom-scrollbar::-webkit-scrollbar-track {
          background: rgba(15, 23, 42, 0.3);
        }
        .custom-scrollbar::-webkit-scrollbar-thumb {
          background: rgba(6, 182, 212, 0.3);
          border-radius: 3px;
        }
        .custom-scrollbar::-webkit-scrollbar-thumb:hover {
          background: rgba(6, 182, 212, 0.5);
        }
      `}</style>
    </div>
  );
}