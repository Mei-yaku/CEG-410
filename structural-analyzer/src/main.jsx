import React, { useState } from 'react'
import ReactDOM from 'react-dom/client'
import FrameAnalyzer from './App.jsx'
import StructuralAnalyzer from '../structural-analyzer.jsx'
import './index.css'

const button = {
  position: 'fixed', right: 20, bottom: 20, zIndex: 2000,
  padding: '12px 18px', background: '#3b82f6', color: 'white',
  border: 'none', borderRadius: 8, cursor: 'pointer',
  boxShadow: '0 4px 12px rgba(0, 0, 0, 0.2)'
}

function Root() {
  const [active, setActive] = useState('frame')
  const isFrame = active === 'frame'
  return (
    <>
      {/* Both stay loaded, so switching keeps what you typed */}
      <div style={{ display: isFrame ? 'block' : 'none' }}><FrameAnalyzer /></div>
      <div style={{ display: isFrame ? 'none' : 'block' }}><StructuralAnalyzer /></div>
      <button style={button} onClick={() => setActive(isFrame ? 'structural' : 'frame')}>
        Switch to {isFrame ? 'Structural' : 'Frame'} Analyzer
      </button>
    </>
  )
}

ReactDOM.createRoot(document.getElementById('root')).render(
  <React.StrictMode>
    <Root />
  </React.StrictMode>,
)
