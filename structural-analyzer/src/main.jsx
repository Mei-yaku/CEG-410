import React, { useState } from 'react'
import ReactDOM from 'react-dom/client'
import FrameAnalyzer from './App.jsx'
import StructuralAnalyzer from '../structural-analyzer.jsx'
import TrussAnalyzer from './TrussAnalyzer.jsx'
import './index.css'

const tools = [
  { name: 'Frame', Tool: FrameAnalyzer },
  { name: 'Structural', Tool: StructuralAnalyzer },
  { name: 'Truss', Tool: TrussAnalyzer },
]

const bar = {
  position: 'fixed', right: 20, bottom: 20, zIndex: 2000, display: 'flex', gap: 4,
  padding: 4, background: 'white', border: '1px solid #e5e7eb', borderRadius: 10,
  boxShadow: '0 4px 12px rgba(0, 0, 0, 0.2)'
}

function Root() {
  const [active, setActive] = useState('Frame')
  return (
    <>
      {/* All stay loaded, so switching keeps what you typed */}
      {tools.map(({ name, Tool }) => (
        <div key={name} style={{ display: active === name ? 'block' : 'none' }}><Tool /></div>
      ))}
      <nav style={bar}>
        {tools.map(({ name }) => (
          <button key={name} onClick={() => setActive(name)} style={{
            padding: '10px 14px', border: 'none', borderRadius: 8, cursor: 'pointer',
            background: active === name ? '#3b82f6' : 'transparent',
            color: active === name ? 'white' : '#374151'
          }}>{name}</button>
        ))}
      </nav>
    </>
  )
}

ReactDOM.createRoot(document.getElementById('root')).render(
  <React.StrictMode>
    <Root />
  </React.StrictMode>,
)
