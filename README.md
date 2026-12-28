# AstraLaunch — Payload & Flight Requirements Simulator

AstraLaunch is an educational aerospace physics and flight-simulation web application built with **Python (Flask, NumPy, SciPy, Pandas)** on the backend and **HTML/JavaScript (Chart.js)** on the frontend. Users can enter payload dimensions and mass, configure a hypothetical launch vehicle and target altitude, and run a simplified two-dimensional ascent simulation in the browser.

> **Educational Scope & Disclaimer:** AstraLaunch is an educational model using simplified two-dimensional point-mass physics and illustrative vehicle parameters. It does **not** model full 3D orbital mechanics, staging, or Earth rotation, and it is **not** intended for real launch planning, flight guidance, or engineering certification.

---

## Features

- **Payload Envelope & Volume Checks:** Estimates rectangular payload volume and checks basic fairing clearance and volume comparisons.
- **Gravity & Orbital Speed Estimates:** Computes altitude-dependent Newtonian gravitational acceleration ($g(r) = \mu / r^2$) and circular orbital speed ($v_{\text{orb}} = \sqrt{\mu / r}$).
- **Rocket Equation & Propellant Sizing:** Calculates ideal $\Delta v$ from mass ratio and specific impulse ($I_{\text{sp}}$), as well as estimated ideal propellant requirements for a target $\Delta v$ (including an illustrative loss margin).
- **2D Ascent Simulation (`scipy.integrate.solve_ivp`):** Integrates horizontal and vertical position, velocity, acceleration, vehicle mass, propellant mass, aerodynamic drag, and dynamic pressure over time with non-negative propellant guards.
- **Interactive Web Interface:** Captures inputs via HTML and renders summary metrics and trajectory/speed charts returned from `/api/simulate`.

---

## Repository Structure

```text
astralaunch/
├── .gitignore
├── README.md
├── requirements.txt
├── simulation.py          # Core physics, sizing, and 2D ODE flight simulation
├── app.py                 # Flask web server and /api/simulate JSON endpoint
└── templates/
    └── index.html         # Browser UI and Chart.js visualizations
```

---

## Running Locally

1. **Clone the repository and enter the project folder:**
   ```bash
   git clone https://github.com/vihaan-sharath-r/astralaunch.git
   cd astralaunch
   ```

2. **Create and activate a virtual environment (recommended):**
   ```bash
   python -m venv .venv
   source .venv/bin/activate   # On Windows: .venv\Scripts\activate
   ```

3. **Install dependencies:**
   ```bash
   pip install -r requirements.txt
   ```

4. **Start the Flask server:**
   ```bash
   python app.py
   ```
   Open `http://localhost:5000` in your browser.

---

## Deploying on Render (Free Web Service)

1. Push your repository files (`app.py`, `simulation.py`, `requirements.txt`, and `templates/index.html`) to GitHub.
2. In **Render**, create a new **Web Service** connected to your GitHub repository.
3. Configure the service settings:
   - **Build Command:** `pip install -r requirements.txt`
   - **Start Command:** `gunicorn app:app --bind 0.0.0.0:$PORT`
   - **Plan:** Free
4. Deploy and open the generated `.onrender.com` URL.

*Note on free-tier hosting:* Free web instances may spin down after periods of inactivity and take extra time to wake up on the next request, and any local filesystem changes are ephemeral.

---

## Key Modeling Assumptions

- **Spherical Earth & Point Mass:** Gravity uses a spherical Earth model with mean radius $R_E$ and standard gravitational parameter $\mu$; aerodynamic drag acts opposite the velocity vector on a point mass.
- **Simplified Atmosphere:** Atmospheric density follows a simple exponential approximation up to a cutoff altitude and is zero above that cutoff.
- **Prescribed Pitch Profile:** Thrust direction follows a smooth pitch-over schedule from vertical toward a configured angle rather than closed-loop guidance or orbital insertion burns.
