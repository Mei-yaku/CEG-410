import React, { useState } from 'react';
import { analyzeTruss, jointName } from './truss.js';
import styles from './trussStyles.js';

const joint = (x, y, support = 'free', fx = 0, fy = 0) => ({ x: String(x), y: String(y), support, fx: String(fx), fy: String(fy) });

const EXAMPLE_JOINTS = [joint(0, 0, 'pinned'), joint(4, 0, 'free', 0, 20), joint(8, 0, 'roller'), joint(2, 3, 'free', 10, 0), joint(6, 3)];
const EXAMPLE_MEMBERS = [[0, 1], [1, 2], [3, 4], [0, 3], [3, 1], [1, 4], [4, 2]].map(([start, end]) => ({ start, end }));

const colorOf = (force) => (force > 0 ? '#3b82f6' : force < 0 ? '#ef4444' : '#94a3b8');
const natureOf = (force) => (force > 0 ? 'Tension' : force < 0 ? 'Compression' : 'Zero force');

function TrussView({ joints, members, results }) {
  const pts = joints.map((j) => ({ x: Number(j.x) || 0, y: Number(j.y) || 0 }));
  const xs = pts.map((p) => p.x);
  const ys = pts.map((p) => p.y);
  const minX = Math.min(...xs);
  const minY = Math.min(...ys);
  const scale = Math.min(640 / (Math.max(...xs) - minX || 1), 320 / (Math.max(...ys) - minY || 1));
  const offX = (800 - (Math.max(...xs) - minX) * scale) / 2;
  const offY = (460 - (Math.max(...ys) - minY) * scale) / 2;
  const P = (i) => ({ x: offX + (pts[i].x - minX) * scale, y: 460 - offY - (pts[i].y - minY) * scale });

  const arrow = (key, p, dx, dy, label) => {
    const x1 = p.x - dx * 55;
    const y1 = p.y - dy * 55;
    const tip = { x: p.x - dx * 9, y: p.y - dy * 9 };
    return (
      <g key={key}>
        <line x1={x1} y1={y1} x2={tip.x} y2={tip.y} stroke="#16a34a" strokeWidth="3" />
        <polygon points={`${tip.x},${tip.y} ${tip.x - dx * 11 - dy * 6},${tip.y - dy * 11 + dx * 6} ${tip.x - dx * 11 + dy * 6},${tip.y - dy * 11 - dx * 6}`} fill="#16a34a" />
        <text x={dy ? x1 : (x1 + tip.x) / 2} y={dy ? y1 - dy * 12 + 4 : y1 - 9} textAnchor="middle" fontSize="13" fill="#166534">{label}</text>
      </g>
    );
  };

  return (
    <svg viewBox="0 0 800 460" style={{ width: '100%', height: '100%' }}>
      {members.map((m, k) => {
        if (!joints[m.start] || !joints[m.end]) return null;
        const a = P(m.start);
        const b = P(m.end);
        const force = results?.members[k]?.force;
        const mid = { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
        return (
          <g key={k}>
            <line x1={a.x} y1={a.y} x2={b.x} y2={b.y} stroke={results ? colorOf(force) : '#94a3b8'} strokeWidth="6" strokeLinecap="round" />
            {results && (
              <g>
                <rect x={mid.x - 30} y={mid.y - 11} width="60" height="22" rx="5" fill="white" stroke={colorOf(force)} />
                <text x={mid.x} y={mid.y + 4} textAnchor="middle" fontSize="12" fontWeight="bold" fill="#1f2937">{Math.abs(force).toFixed(2)}</text>
              </g>
            )}
          </g>
        );
      })}
      {joints.map((j, i) => {
        const p = P(i);
        const fx = Number(j.fx) || 0;
        const fy = Number(j.fy) || 0;
        return (
          <g key={i}>
            {j.support === 'pinned' && <polygon points={`${p.x},${p.y + 7} ${p.x - 14},${p.y + 32} ${p.x + 14},${p.y + 32}`} fill="#60a5fa" stroke="#1e40af" strokeWidth="2" />}
            {j.support === 'roller' && (
              <g>
                <polygon points={`${p.x},${p.y + 7} ${p.x - 14},${p.y + 26} ${p.x + 14},${p.y + 26}`} fill="#10b981" stroke="#065f46" strokeWidth="2" />
                <circle cx={p.x - 7} cy={p.y + 32} r="4" fill="white" stroke="#065f46" strokeWidth="2" />
                <circle cx={p.x + 7} cy={p.y + 32} r="4" fill="white" stroke="#065f46" strokeWidth="2" />
              </g>
            )}
            {fx !== 0 && arrow('fx', p, Math.sign(fx), 0, `${Math.abs(fx)} kN`)}
            {fy !== 0 && arrow('fy', p, 0, Math.sign(fy), `${Math.abs(fy)} kN`)}
            <circle cx={p.x} cy={p.y} r="8" fill="#f59e0b" stroke="#b45309" strokeWidth="2" />
            <text x={p.x + 13} y={p.y - 10} fontSize="15" fontWeight="bold" fill="#1f2937">{jointName(i)}</text>
          </g>
        );
      })}
    </svg>
  );
}

export default function TrussAnalyzer() {
  const [joints, setJoints] = useState(EXAMPLE_JOINTS);
  const [members, setMembers] = useState(EXAMPLE_MEMBERS);
  const [panel, setPanel] = useState('joints');
  const [results, setResults] = useState(null);
  const [error, setError] = useState('');

  // Any edit clears old results, so numbers on screen always match the inputs
  const clear = () => { setResults(null); setError(''); };
  const editJoint = (i, key, value) => { clear(); setJoints(joints.map((j, n) => (n === i ? { ...j, [key]: value } : j))); };
  const editMember = (k, key, value) => { clear(); setMembers(members.map((m, n) => (n === k ? { ...m, [key]: Number(value) } : m))); };

  const removeJoint = (i) => {
    clear();
    setJoints(joints.filter((_, n) => n !== i));
    setMembers(members
      .filter((m) => m.start !== i && m.end !== i)
      .map((m) => ({ start: m.start > i ? m.start - 1 : m.start, end: m.end > i ? m.end - 1 : m.end })));
  };

  const analyze = () => {
    try {
      setResults(analyzeTruss(joints, members));
      setError('');
    } catch (e) {
      setResults(null);
      setError(e.message);
    }
  };

  const input = (label, i, key) => (
    <div>
      <label style={styles.label}>{label}</label>
      <input type="number" value={joints[i][key]} onChange={(e) => editJoint(i, key, e.target.value)} style={styles.input} />
    </div>
  );

  const two = { display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.5rem', marginBottom: '0.5rem' };
  const head = { display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '0.5rem' };
  const name = { fontSize: '0.75rem', color: '#3b82f6', fontWeight: '600' };
  const remove = { ...styles.button, background: 'transparent', color: '#ef4444', border: 'none' };
  const cell = { padding: '0.625rem', textAlign: 'left', borderBottom: '1px solid #f3f4f6' };
  const title = { ...styles.sectionTitle, marginBottom: '1rem' };

  return (
    <div style={styles.container}>
      <header style={styles.header}>
        <div style={{ padding: '1rem 1.5rem', display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
          <div>
            <h1 style={styles.title}>Truss Analyzer</h1>
            <p style={styles.subtitle}>Method of Joints - statically determinate plane trusses</p>
          </div>
          <button onClick={analyze} style={styles.analyzeBtn}>Analyze</button>
        </div>
      </header>

      <div style={{ display: 'flex' }}>
        <aside style={{ ...styles.sidebar, flexShrink: 0 }}>
          <div style={{ display: 'flex', gap: '0.25rem', background: '#f3f4f6', padding: '0.25rem', borderRadius: '0.5rem', marginBottom: '1.5rem' }}>
            {['joints', 'members'].map((p) => (
              <button key={p} onClick={() => setPanel(p)} style={{ ...styles.tab, ...(panel === p ? styles.tabActive : {}) }}>
                {p.charAt(0).toUpperCase() + p.slice(1)}
              </button>
            ))}
          </div>

          {panel === 'joints' && (
            <section>
              <div style={head}>
                <h3 style={styles.sectionTitle}>Joints & loads</h3>
                <button onClick={() => { clear(); setJoints([...joints, joint(0, 0)]); }} disabled={joints.length >= 26} style={styles.button}>+ Add</button>
              </div>
              {joints.map((j, i) => (
                <div key={i} style={styles.card}>
                  <div style={head}>
                    <span style={name}>Joint {jointName(i)}</span>
                    {joints.length > 2 && <button onClick={() => removeJoint(i)} style={remove}>✕</button>}
                  </div>
                  <div style={two}>{input('X (m)', i, 'x')}{input('Y (m)', i, 'y')}</div>
                  <div style={two}>{input('Load → (kN)', i, 'fx')}{input('Load ↓ (kN)', i, 'fy')}</div>
                  <label style={styles.label}>Support</label>
                  <select value={j.support} onChange={(e) => editJoint(i, 'support', e.target.value)} style={styles.select}>
                    <option value="free">Free</option>
                    <option value="pinned">Pinned</option>
                    <option value="roller">Roller (vertical reaction)</option>
                  </select>
                </div>
              ))}
            </section>
          )}

          {panel === 'members' && (
            <section>
              <div style={head}>
                <h3 style={styles.sectionTitle}>Members</h3>
                <button onClick={() => { clear(); setMembers([...members, { start: 0, end: 1 }]); }} style={styles.button}>+ Add</button>
              </div>
              {members.map((m, k) => (
                <div key={k} style={styles.card}>
                  <div style={head}>
                    <span style={name}>Member {jointName(m.start)}{jointName(m.end)}</span>
                    <button onClick={() => { clear(); setMembers(members.filter((_, n) => n !== k)); }} style={remove}>✕</button>
                  </div>
                  <div style={two}>
                    {['start', 'end'].map((key) => (
                      <select key={key} value={m[key]} onChange={(e) => editMember(k, key, e.target.value)} style={styles.select}>
                        {joints.map((_, i) => <option key={i} value={i}>Joint {jointName(i)}</option>)}
                      </select>
                    ))}
                  </div>
                </div>
              ))}
            </section>
          )}
        </aside>

        <main style={{ flex: 1, minWidth: 0, padding: '2rem' }}>
          {error && <div style={{ ...styles.resultCard, marginBottom: '1.5rem', color: '#b91c1c', background: '#fef2f2', borderColor: '#fecaca' }}>{error}</div>}

          <div style={{ height: '500px', marginBottom: '1.5rem', background: 'white', borderRadius: '1rem', padding: '1rem', border: '1px solid #e5e7eb' }}>
            <TrussView joints={joints} members={members} results={results} />
          </div>

          {results && (
            <>
              <p style={{ fontSize: '0.875rem', color: '#6b7280', marginBottom: '1.5rem' }}>
                <span style={{ color: '#3b82f6', fontWeight: 600 }}>Blue: tension</span> · <span style={{ color: '#ef4444', fontWeight: 600 }}>Red: compression</span> · Grey: zero force · Forces in kN · Statically determinate: {results.count}
              </p>

              <div style={{ display: 'grid', gridTemplateColumns: '2fr 1fr', gap: '1.5rem', marginBottom: '1.5rem' }}>
                <div style={styles.resultCard}>
                  <h3 style={title}>Member forces</h3>
                  <table style={{ width: '100%', fontSize: '0.875rem', borderCollapse: 'collapse' }}>
                    <thead>
                      <tr>{['Member', 'Length (m)', 'Force (kN)', 'Nature'].map((h) => <th key={h} style={cell}>{h}</th>)}</tr>
                    </thead>
                    <tbody>
                      {results.members.map((m) => (
                        <tr key={m.name}>
                          <td style={{ ...cell, fontWeight: 600 }}>{m.name}</td>
                          <td style={cell}>{m.L.toFixed(3)}</td>
                          <td style={cell}>{Math.abs(m.force).toFixed(3)}</td>
                          <td style={{ ...cell, color: colorOf(m.force), fontWeight: 600 }}>{natureOf(m.force)}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
                <div style={styles.resultCard}>
                  <h3 style={title}>Support reactions</h3>
                  {results.reactions.map((r) => (
                    <div key={r.name} style={{ display: 'flex', justifyContent: 'space-between', padding: '0.375rem 0', fontSize: '0.875rem' }}>
                      <span style={{ color: '#6b7280' }}>{r.name} ({r.dir === 'x' ? '→' : '↑'}):</span>
                      <span style={{ fontWeight: 600 }}>{r.value.toFixed(3)} kN</span>
                    </div>
                  ))}
                </div>
              </div>

              <div style={styles.resultCard}>
                <h3 style={title}>Working (tension positive)</h3>
                {results.steps.map((s) => (
                  <div key={s.title} style={{ marginBottom: '1rem' }}>
                    <div style={{ fontWeight: 600, fontSize: '0.875rem', marginBottom: '0.25rem' }}>{s.title}</div>
                    {s.lines.map((l) => <div key={l} style={{ fontFamily: 'monospace', fontSize: '0.8125rem', color: '#374151', padding: '0.125rem 0' }}>{l}</div>)}
                  </div>
                ))}
              </div>
            </>
          )}
        </main>
      </div>
    </div>
  );
}
