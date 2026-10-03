import { createRoot } from 'react-dom/client';
import { createAdapter } from './adapters';
import { App } from './App';
import './styles.css';

const adapter = createAdapter();
createRoot(document.getElementById('root')!).render(<App adapter={adapter} />);
