from flask import Flask, jsonify, render_template, request
from simulation import run_full_mission

app = Flask(__name__)


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/health")
def health():
    return jsonify({"status": "ok"})


@app.route("/api/simulate", methods=["POST"])
def simulate():
    data = request.get_json(silent=True) or {}

    try:
        payload = {
            "name": str(data.get("payloadName", "Illustrative Payload")).strip() or "Illustrative Payload",
            "length_m": float(data["lengthM"]),
            "width_m": float(data["widthM"]),
            "height_m": float(data["heightM"]),
            "mass_kg": float(data["payloadMassKg"]),
        }
        fairing = {
            "name": "Illustrative 3.0m Fairing",
            "max_diameter_m": float(data.get("fairingDiamM", 3.0)),
            "usable_height_m": float(data.get("fairingHeightM", 5.5)),
        }
        mission = {
            "orbit_type": "LEO (Illustrative Circular Target)",
            "target_altitude_km": float(data["targetAltKm"]),
            "illustrative_loss_margin_mps": float(data.get("lossMarginMps", 1500.0)),
        }
        vehicle = {
            "name": "Illustrative Single-Stage Demonstrator",
            "dry_mass_kg": float(data["dryMassKg"]),
            "initial_propellant_kg": float(data["propMassKg"]),
            "thrust_n": float(data["thrustN"]),
            "isp_s": float(data["ispS"]),
            "drag_area_m2": float(data.get("dragAreaM2", 7.1)),
            "drag_coeff": float(data.get("dragCoeff", 0.35)),
            "sim_duration_s": float(data.get("simDurationS", 320.0)),
            "pitch_over_start_s": 12.0,
            "pitch_over_end_s": 240.0,
            "max_pitch_deg": 82.0,
        }

        result = run_full_mission(payload, fairing, mission, vehicle)
        return jsonify(result)

    except (KeyError, TypeError, ValueError) as exc:
        return jsonify({"error": f"Invalid input: {exc}"}), 400
    except Exception as exc:
        return jsonify({"error": f"Simulation error: {exc}"}), 500


if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5000, debug=False)
