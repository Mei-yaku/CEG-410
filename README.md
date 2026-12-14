# CEG-410: Truss Analyzer

A web app for analysing statically determinate plane trusses using the method of joints.

**Live app:** https://ceg-410-one.vercel.app

## What it does

- Solves member forces and marks each as tension, compression or zero force
- Calculates support reactions
- Draws a labelled diagram of the truss
- Shows the working: support reactions, then joint-by-joint equilibrium
- Says when a truss is unstable or statically indeterminate

## How to use it

1. **Joints:** enter X and Y (m), any loads (kN, right and down are positive) and the support type.
2. **Members:** choose the two joints each member connects.
3. Click **Analyze**.

The app opens with a worked example.

## Method

At every joint, ΣFx = 0 and ΣFy = 0. A truss is solvable when m + r = 2j and it is geometrically stable (m = members, r = reaction components, j = joints). Tension is positive.

## Limitations

- Statically determinate trusses only
- Loads act at joints only
- Member self-weight is not included
- Roller supports give a vertical reaction only
- No member design

## Run it locally

Install [Node.js](https://nodejs.org) (LTS), then:

```
git clone https://github.com/Mei-yaku/CEG-410.git
cd CEG-410/structural-analyzer
npm ci
npm run dev
```

Open the `localhost` link shown in the terminal.

## Project files

All paths are inside `structural-analyzer/`.

| File | Purpose |
|---|---|
| `src/truss.js` | Truss calculations and working |
| `src/TrussAnalyzer.jsx` | Truss analyzer screen |
| `src/trussStyles.js` | Styling |
| `src/main.jsx` | Starts the app |

Built with React and Vite, and hosted on Vercel. Pushing to `main` updates the live app.

## Older code (not part of the live app)

The frame analyzer (`src/App.jsx`), the beam analyzer (`structural-analyzer.jsx`) and the other loose `.jsx` files are kept for reference. The frame and beam analyzers have known calculation errors, so do not rely on their results.
