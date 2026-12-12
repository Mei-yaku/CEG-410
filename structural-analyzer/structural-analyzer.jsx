import React, { useState, useEffect } from 'react';
import { XAxis, YAxis, CartesianGrid, Tooltip, Area, AreaChart, ResponsiveContainer } from 'recharts';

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

const styles = {
  container: {
    minHeight: '100vh',
    background: 'linear-gradient(to bottom right, #f9fafb, #e5e7eb)',
    color: '#111827',
    fontFamily: 'system-ui, -apple-system, sans-serif'
  },
  header: {
    background: 'rgba(255, 255, 255, 0.8)',
    backdropFilter: 'blur(20px)',
    borderBottom: '1px solid #e5e7eb',
    position: 'sticky',
    top: 0,
    zIndex: 1000,
    boxShadow: '0 1px 3px 0 rgba(0, 0, 0, 0.1)'
  },
  title: {
    fontSize: '1.5rem',
    fontWeight: '300',
    color: '#111827',
    letterSpacing: '-0.025em'
  },
  subtitle: {
    fontSize: '0.75rem',
    color: '#6b7280',
    marginTop: '0.25rem'
  },
  analyzeBtn: {
    padding: '0.625rem 1.5rem',
    background: '#3b82f6',
    color: 'white',
    fontSize: '0.875rem',
    fontWeight: '500',
    borderRadius: '0.5rem',
    border: 'none',
    cursor: 'pointer',
    boxShadow: '0 4px 6px -1px rgba(59, 130, 246, 0.3)',
    transition: 'all 0.3s'
  },
  sidebar: {
    width: '20rem',
    background: 'rgba(255, 255, 255, 0.8)',
    backdropFilter: 'blur(20px)',
    borderRight: '1px solid #e5e7eb',
    padding: '1.5rem',
    overflowY: 'auto',
    height: 'calc(100vh - 80px)',
    position: 'sticky',
    top: '80px'
  },
  sectionTitle: {
    fontSize: '0.75rem',
    fontWeight: '600',
    color: '#374151',
    marginBottom: '0.75rem',
    textTransform: 'uppercase',
    letterSpacing: '0.05em'
  },
  input: {
    width: '100%',
    padding: '0.5rem 0.75rem',
    background: '#f9fafb',
    border: '1px solid #d1d5db',
    borderRadius: '0.5rem',
    color: '#111827',
    fontSize: '0.875rem',
    outline: 'none',
    transition: 'border-color 0.2s'
  },
  label: {
    fontSize: '0.75rem',
    color: '#6b7280',
    marginBottom: '0.25rem',
    display: 'block'
  },
  select: {
    width: '100%',
    padding: '0.5rem',
    background: '#f9fafb',
    border: '1px solid #d1d5db',
    borderRadius: '0.5rem',
    color: '#111827',
    fontSize: '0.875rem'
  },
  card: {
    padding: '0.75rem',
    background: 'white',
    border: '1px solid #e5e7eb',
    borderRadius: '0.75rem',
    marginBottom: '0.75rem',
    boxShadow: '0 1px 2px 0 rgba(0, 0, 0, 0.05)'
  },
  button: {
    padding: '0.375rem 0.75rem',
    background: '#dbeafe',
    color: '#1e40af',
    border: '1px solid #bfdbfe',
    borderRadius: '0.5rem',
    cursor: 'pointer',
    fontSize: '0.75rem',
    fontWeight: '500'
  },
  tab: {
    flex: 1,
    padding: '0.625rem',
    fontSize: '0.75rem',
    fontWeight: '500',
    border: 'none',
    background: 'transparent',
    color: '#6b7280',
    cursor: 'pointer',
    transition: 'all 0.2s',
    borderRadius: '0.5rem'
  },
  tabActive: {
    background: '#3b82f6',
    color: 'white',
    boxShadow: '0 1px 3px 0 rgba(59, 130, 246, 0.3)'
  },
  viewBtn: {
    padding: '0.5rem 1.5rem',
    fontSize: '0.875rem',
    fontWeight: '500',
    borderRadius: '0.5rem',
    border: 'none',
    cursor: 'pointer',
    transition: 'all 0.3s'
  },
  viewBtnActive: {
    background: '#3b82f6',
    color: 'white',
    boxShadow: '0 4px 6px -1px rgba(59, 130, 246, 0.3)'
  },
  viewBtnInactive: {
    background: 'white',
    color: '#6b7280',
    border: '1px solid #e5e7eb'
  },
  resultCard: {
    padding: '1.5rem',
    background: 'white',
    border: '1px solid #e5e7eb',
    borderRadius: '1rem',
    boxShadow: '0 1px 3px 0 rgba(0, 0, 0, 0.1)'
  },
  gradientCard: {
    padding: '1rem',
    borderRadius: '1rem',
    boxShadow: '0 1px 3px 0 rgba(0, 0, 0, 0.1)'
  }
};

function BeamView({ nodes, loads, length }) {
  const x = (p) => 50 + (Math.max(0, Math.min(p, length)) / (length || 1)) * 700;
  return (
    <svg viewBox="0 0 800 300" style={{ width: '100%', height: '100%' }}>
      <line x1={x(0)} y1="170" x2={x(length)} y2="170" stroke="#94a3b8" strokeWidth="10" strokeLinecap="round" />
      {loads.map((l) => {
        if (l.loadType === 'point') {
          return (
            <g key={l.id}>
              <line x1={x(l.position)} y1="80" x2={x(l.position)} y2="156" stroke="#ef4444" strokeWidth="3" />
              <polygon points={`${x(l.position)},164 ${x(l.position) - 6},150 ${x(l.position) + 6},150`} fill="#ef4444" />
              <text x={x(l.position)} y="70" textAnchor="middle" fontSize="13" fill="#1f2937">{l.magnitude} kN</text>
            </g>
          );
        }
        const start = x(l.position);
        const end = x(l.endPosition || l.position);
        const w1 = l.magnitude;
        const w2 = l.loadType === 'vdl' ? (l.endMagnitude || 0) : l.magnitude;
        const max = Math.max(Math.abs(w1), Math.abs(w2)) || 1;
        const y1 = 164 - (Math.abs(w1) / max) * 50;
        const y2 = 164 - (Math.abs(w2) / max) * 50;
        return (
          <g key={l.id}>
            <polygon points={`${start},164 ${start},${y1} ${end},${y2} ${end},164`} fill="#3b82f625" stroke="#3b82f6" strokeWidth="2" />
            <text x={(start + end) / 2} y={Math.min(y1, y2) - 8} textAnchor="middle" fontSize="13" fill="#1f2937">
              {l.loadType === 'vdl' ? `${w1} to ${w2}` : w1} kN/m
            </text>
          </g>
        );
      })}
      {nodes.map((n, i) => (
        <g key={n.id}>
          {n.supportType === 'pinned' && <polygon points={`${x(n.position)},176 ${x(n.position) - 14},202 ${x(n.position) + 14},202`} fill="#60a5fa" stroke="#1e40af" strokeWidth="2" />}
          {n.supportType === 'roller' && (
            <g>
              <polygon points={`${x(n.position)},176 ${x(n.position) - 14},196 ${x(n.position) + 14},196`} fill="#10b981" stroke="#065f46" strokeWidth="2" />
              <circle cx={x(n.position) - 7} cy="202" r="4" fill="white" stroke="#065f46" strokeWidth="2" />
              <circle cx={x(n.position) + 7} cy="202" r="4" fill="white" stroke="#065f46" strokeWidth="2" />
            </g>
          )}
          {n.supportType === 'fixed' && <rect x={x(n.position) - 7} y="145" width="14" height="50" fill="#f59e0b" stroke="#b45309" strokeWidth="2" />}
          <circle cx={x(n.position)} cy="170" r="7" fill="#f59e0b" stroke="#b45309" strokeWidth="2" />
          <text x={x(n.position)} y="228" textAnchor="middle" fontSize="13" fontWeight="bold" fill="#1f2937">{i} ({n.position.toFixed(2)} m)</text>
        </g>
      ))}
    </svg>
  );
}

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
  const [view, setView] = useState('structure');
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

  const setNode = (idx, value) => {
    const next = [...nodes];
    next[idx].supportType = value;
    setNodes(next);
  };

  const setLoad = (idx, field, value) => {
    const next = [...loads];
    next[idx][field] = value;
    setLoads(next);
  };

  const changeLoadType = (idx, type) => {
    const next = [...loads];
    next[idx].loadType = type;
    if (type === 'udl' || type === 'vdl') next[idx].endPosition = Math.min(next[idx].position + 2, totalLength);
    if (type === 'vdl') next[idx].endMagnitude = 20;
    setLoads(next);
  };

  const field = (label, value, onChange) => (
    <div>
      <label style={styles.label}>{label}</label>
      <input type="number" value={value} onChange={(e) => onChange(parseFloat(e.target.value))} style={styles.input} />
    </div>
  );
  const design = (key, label, fallback) =>
    field(label, designParams[key], (v) => setDesignParams({ ...designParams, [key]: v || fallback }));

  const two = { display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.5rem' };
  const list = { display: 'flex', flexDirection: 'column', gap: '0.5rem', maxHeight: '400px', overflowY: 'auto' };
  const name = { fontSize: '0.75rem', color: '#3b82f6', fontWeight: '600' };
  const row = { display: 'flex', justifyContent: 'space-between', marginBottom: '0.5rem' };
  const line = { display: 'flex', justifyContent: 'space-between', fontSize: '0.875rem', padding: '0.375rem 0' };
  const heading = { ...styles.sectionTitle, marginBottom: '1rem' };

  const stat = (label, value, unit, from, to, color) => (
    <div style={{ ...styles.gradientCard, background: `linear-gradient(135deg, ${from}, ${to})`, color }}>
      <div style={{ fontSize: '0.75rem', marginBottom: '0.5rem' }}>{label}</div>
      <div style={{ fontSize: '1.5rem', fontWeight: 'bold' }}>{value}</div>
      <div style={{ fontSize: '0.75rem' }}>{unit}</div>
    </div>
  );

  const diagram = (data, color, label) => (
    <ResponsiveContainer width="100%" height="100%">
      <AreaChart data={data} margin={{ top: 10, right: 20, bottom: 20, left: 10 }}>
        <CartesianGrid strokeDasharray="3 3" stroke="#e5e7eb" />
        <XAxis dataKey="x" tick={{ fill: '#6b7280', fontSize: 12 }} label={{ value: 'Position (m)', position: 'insideBottom', offset: -10, fill: '#6b7280' }} />
        <YAxis tick={{ fill: '#6b7280', fontSize: 12 }} label={{ value: label, angle: -90, position: 'insideLeft', fill: '#6b7280' }} />
        <Tooltip />
        <Area type="monotone" dataKey="value" stroke={color} strokeWidth={2} fill={color + '25'} />
      </AreaChart>
    </ResponsiveContainer>
  );

  return (
    <div style={styles.container}>
      <header style={styles.header}>
        <div style={{ padding: '1rem 1.5rem', display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
          <div>
            <h1 style={styles.title}>Structural Analyzer</h1>
            <p style={styles.subtitle}>Slope-Deflection Analysis & Beam Design</p>
          </div>
          <button onClick={analyze} style={styles.analyzeBtn}>Analyze</button>
        </div>
      </header>

      <div style={{ display: 'flex' }}>
        <aside style={{ ...styles.sidebar, flexShrink: 0 }}>
          <section style={{ marginBottom: '1.5rem' }}>
            <h3 style={styles.sectionTitle}>Geometry & Material</h3>
            <div style={{ display: 'flex', flexDirection: 'column', gap: '0.5rem' }}>
              {field('Span Length (m)', totalLength, (v) => setTotalLength(v || 10))}
              {field("Young's Modulus (GPa)", youngModulus, (v) => setYoungModulus(v || 200))}
              {field('Moment of Inertia', momentInertia, (v) => setMomentInertia(v || 1))}
            </div>
          </section>

          <div style={{ display: 'flex', gap: '0.25rem', background: '#f3f4f6', padding: '0.25rem', borderRadius: '0.5rem', marginBottom: '1.5rem' }}>
            {['nodes', 'loads', 'design'].map((tab) => (
              <button key={tab} onClick={() => setActiveTab(tab)} style={{ ...styles.tab, ...(activeTab === tab ? styles.tabActive : {}) }}>
                {tab.charAt(0).toUpperCase() + tab.slice(1)}
              </button>
            ))}
          </div>

          {activeTab === 'nodes' && (
            <section>
              <h3 style={styles.sectionTitle}>Nodes</h3>
              <div style={{ marginBottom: '0.75rem' }}>
                <label style={styles.label}>Number of nodes</label>
                <input type="number" min="2" max="10" value={numNodes} onChange={(e) => setNumNodes(parseInt(e.target.value) || 2)} style={styles.input} />
              </div>
              <div style={list}>
                {nodes.map((node, idx) => (
                  <div key={node.id} style={{ ...styles.card, marginBottom: 0 }}>
                    <div style={row}>
                      <span style={name}>Node {idx}</span>
                      <span style={{ fontSize: '0.75rem', color: '#6b7280' }}>{node.position.toFixed(2)} m</span>
                    </div>
                    <label style={styles.label}>Support</label>
                    <select value={node.supportType} onChange={(e) => setNode(idx, e.target.value)} style={styles.select}>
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

          {activeTab === 'loads' && (
            <section>
              <div style={{ ...row, marginBottom: '1rem' }}>
                <h3 style={styles.sectionTitle}>Loads</h3>
                <button onClick={() => setLoads([...loads, { id: loads.length, loadType: 'point', magnitude: 10, position: totalLength / 2 }])} style={styles.button}>+ Add</button>
              </div>
              <div style={list}>
                {loads.map((load, idx) => (
                  <div key={load.id} style={{ ...styles.card, marginBottom: 0 }}>
                    <div style={row}>
                      <span style={name}>Load {idx + 1}</span>
                      <button onClick={() => setLoads(loads.filter((_, i) => i !== idx))} style={{ ...styles.button, background: 'transparent', color: '#ef4444', border: 'none' }}>✕</button>
                    </div>
                    <select value={load.loadType} onChange={(e) => changeLoadType(idx, e.target.value)} style={{ ...styles.select, marginBottom: '0.5rem' }}>
                      <option value="point">Point</option>
                      <option value="udl">UDL</option>
                      <option value="vdl">VDL</option>
                    </select>
                    <div style={two}>
                      {field(`Mag (kN${load.loadType !== 'point' ? '/m' : ''})`, load.magnitude, (v) => setLoad(idx, 'magnitude', v || 0))}
                      {field(load.loadType === 'point' ? 'Pos (m)' : 'Start (m)', load.position, (v) => setLoad(idx, 'position', v || 0))}
                      {load.loadType !== 'point' && field('End (m)', load.endPosition || 0, (v) => setLoad(idx, 'endPosition', v || 0))}
                      {load.loadType === 'vdl' && field('End Mag (kN/m)', load.endMagnitude || 0, (v) => setLoad(idx, 'endMagnitude', v || 0))}
                    </div>
                  </div>
                ))}
              </div>
            </section>
          )}

          {activeTab === 'design' && (
            <section>
              <h3 style={styles.sectionTitle}>Design</h3>
              <label style={styles.label}>Material</label>
              <select value={designParams.material} onChange={(e) => setDesignParams({ ...designParams, material: e.target.value })} style={{ ...styles.select, marginBottom: '0.5rem' }}>
                <option value="concrete">Concrete</option>
                <option value="steel">Steel</option>
              </select>
              {designParams.material === 'concrete' ? (
                <div style={two}>
                  {design('fck', 'fck (MPa)', 25)}
                  {design('fy', 'fy (MPa)', 415)}
                  {design('beamWidth', 'Width (m)', 0.3)}
                  {design('cover', 'Cover (mm)', 40)}
                  {design('barDia', 'Bar Ø (mm)', 16)}
                </div>
              ) : design('fySteelMpa', 'fy (MPa)', 250)}
            </section>
          )}
        </aside>

        <main style={{ flex: 1, minWidth: 0, padding: '2rem' }}>
          <div style={{ display: 'flex', gap: '0.5rem', marginBottom: '1.5rem' }}>
            {['structure', 'bmd', 'sfd'].map((v) => (
              <button key={v} onClick={() => setView(v)} style={{ ...styles.viewBtn, ...(view === v ? styles.viewBtnActive : styles.viewBtnInactive) }}>
                {v.toUpperCase()}
              </button>
            ))}
          </div>

          <div style={{ height: '500px', marginBottom: '1.5rem', background: 'white', borderRadius: '1rem', padding: '1rem', border: '1px solid #e5e7eb' }}>
            {view === 'structure' && <BeamView nodes={nodes} loads={loads} length={totalLength} />}
            {view !== 'structure' && !results && <p style={{ color: '#6b7280', textAlign: 'center', paddingTop: '14rem' }}>Click Analyze to see the diagram</p>}
            {view === 'bmd' && results && diagram(results.momentData, '#f59e0b', 'Moment (kN·m)')}
            {view === 'sfd' && results && diagram(results.shearData, '#3b82f6', 'Shear (kN)')}
          </div>

          {results && (
            <>
              <div style={{ display: 'grid', gridTemplateColumns: 'repeat(3, 1fr)', gap: '1rem', marginBottom: '1.5rem' }}>
                {stat('Max Moment', results.maxMoment.toFixed(3), 'kN·m', '#dbeafe', '#bfdbfe', '#1e3a8a')}
                {stat('Total Reaction', results.nodes.reduce((sum, n) => sum + Math.abs(n.reaction), 0).toFixed(3), 'kN', '#d1fae5', '#a7f3d0', '#064e3b')}
                {stat('Status', '✓ Complete', '', '#fed7aa', '#fdba74', '#78350f')}
              </div>

              <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '1.5rem', marginBottom: '1.5rem' }}>
                <div style={styles.resultCard}>
                  <h3 style={heading}>Beam Design</h3>
                  {(results.design.depth !== undefined ? [
                    ['Depth', `${results.design.depth} mm`],
                    ['Steel Area', `${results.design.steelArea.toFixed(0)} mm²`],
                    ['Bars', `${results.design.numBars} × ${designParams.barDia}Ø`],
                    ['Type', results.design.sectionType],
                  ] : [
                    ['Required Z', `${results.design.requiredZ.toFixed(1)} cm³`],
                    ['Section', results.design.section],
                    ['Utilization', `${results.design.utilization.toFixed(1)}%`],
                  ]).map(([k, v]) => (
                    <div key={k} style={line}><span style={{ color: '#6b7280' }}>{k}:</span><span style={{ fontWeight: '600' }}>{v}</span></div>
                  ))}
                </div>
                <div style={styles.resultCard}>
                  <h3 style={heading}>Support Reactions</h3>
                  {results.nodes.filter((n) => n.supportType !== 'free').map((node) => (
                    <div key={node.id} style={line}>
                      <span style={{ color: '#6b7280' }}>Node {node.id} ({node.position.toFixed(2)} m):</span>
                      <span style={{ fontWeight: '600' }}>{node.reaction.toFixed(3)} kN</span>
                    </div>
                  ))}
                </div>
              </div>
            </>
          )}
        </main>
      </div>

      <style>{`
        input:focus, select:focus {
          border-color: #3b82f6 !important;
          box-shadow: 0 0 0 3px rgba(59, 130, 246, 0.1);
        }
      `}</style>
    </div>
  );
}
