from flask import Flask, Response, jsonify, request, render_template
import time
from vision_tracker import VisionTracker

app = Flask(__name__)
tracker = VisionTracker(camera_index=0)
tracker.start()


@app.route("/")
def index():
    return render_template("index.html")


def gen_mjpeg():
    while True:
        frame = tracker.get_frame_jpeg()
        if frame is not None:
            yield (b"--frame\r\n"
                   b"Content-Type: image/jpeg\r\n\r\n" + frame + b"\r\n")
        time.sleep(0.03)


@app.route("/video_feed")
def video_feed():
    return Response(gen_mjpeg(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/api/telemetry")
def api_telemetry():
    return jsonify({
        "telemetry": tracker.get_telemetry(),
        "ports": tracker.list_serial_ports()
    })


@app.route("/api/config", methods=["POST"])
def api_config():
    data = request.get_json(force=True) or {}
    if "mode" in data or "color" in data:
        tracker.set_mode(data.get("mode", tracker.mode), data.get("color"))
    if data.get("serial_port"):
        ok, msg = tracker.connect_serial(data["serial_port"])
        return jsonify({"ok": ok, "message": msg})
    return jsonify({"ok": True})


if __name__ == "__main__":
    print("======================================================")
    print(" Robo Vision Tracker - LIMIAR / ECOSHUB")
    print(" Acesse o painel em: http://localhost:5000")
    print("======================================================")
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)

@app.route("/api/export/csv")
def api_export_csv():
    t = tracker.get_telemetry()
    csv_data = (
        "modo,detectado,comando,angulo_graus,offset_px,fps,pacote_serial\n"
        f"{t['mode']},{t['detected']},{t['command']},{t['angle_deg']},{t['offset_px']},{t['fps']},{t['last_packet']}\n"
    )
    return Response(
        csv_data,
        mimetype="text/csv",
        headers={"Content-Disposition": "attachment; filename=telemetria_robo_4wd.csv"}
    )
