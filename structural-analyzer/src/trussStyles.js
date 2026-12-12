// Same look as the Frame Analyzer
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

export default styles;
