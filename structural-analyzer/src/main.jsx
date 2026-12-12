import React from 'react'
import ReactDOM from 'react-dom/client'
import FrameAnalyzer from './App.jsx'
import StructuralAnalyzer from '../structural-analyzer.jsx'
import './index.css'

const isStructural = window.location.search === '?structural'
if (isStructural) {
  const script = document.createElement('script')
  script.src = 'https://cdn.tailwindcss.com'
  document.head.appendChild(script)
}
const App = isStructural ? StructuralAnalyzer : FrameAnalyzer
const button = {
  position: 'fixed', right: 20, bottom: 20, zIndex: 2000,
  padding: '12px 18px', background: '#111827', color: 'white',
  borderRadius: 8, textDecoration: 'none', fontFamily: 'sans-serif'
}

ReactDOM.createRoot(document.getElementById('root')).render(
  <React.StrictMode>
    <App />
    <a href={isStructural ? '/' : '/?structural'} style={button}>
      Switch to {isStructural ? 'Frame' : 'Structural'} Analyzer
    </a>
  </React.StrictMode>,
)
