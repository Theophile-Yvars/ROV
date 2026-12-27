import { StrictMode } from 'react'
import { createRoot } from 'react-dom/client'
import './index.css'
import App from './App.tsx'
import { RosProvider } from './hooks/RosContext'

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <RosProvider>
      <App />
    </RosProvider>
  </StrictMode>,
)