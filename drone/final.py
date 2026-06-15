from flask import Flask, render_template, Response, jsonify, request
import cv2
from ultralytics import YOLO
from datetime import datetime
import shutil
import os
from pymavlink import mavutil
from threading import Thread
import time
import serial.tools.list_ports
RTSP_URL = "rtsp://localhost/live"

# Initialize camera
camera = cv2.VideoCapture(0)

# Open the RTSP stream
# camera = cv2.VideoCapture(RTSP_URL)
# time.sleep(10)
# Global variable to hold the drone's current telemetry data
current_telemetry = {
    "lat": "18.464471",
    "lon": "73.86811",
    "alt": "73.867960",
    "groundspeed": 0,
    "airspeed": 0,
    "yaw": 0.2,
    "pitch": 0.3,
    "roll": 0.1,
    "gyro_x": 0,
    "gyro_y": 0,
    "gyro_z": 0,
    "accel_x": 2,
    "accel_y": 3,
    "accel_z": 1,
    "front_sensor": 0,  # New field for front sensor distance
    "back_sensor": 0,   # New field for back sensor distance
    "original": 0,
    "processed_1": 0,  # box
    "processed_2": 0,  # seg
    "ultrasonic_front": 0,
    "ultrasonic_back": 0,
    "ultrasonic_right": 0,
    "ultrasonic_left": 0,
}

# Global variable for the MAVLink connection
connection = None


# Initialize global variables
count = 0
count_frame = 0
classes = [0]  # Person class
framee = {
    'original': None,
    'bounding': None,
    'segmentation': None
}

# Function to scan for available COM ports
def scan_com_ports():
    com_ports = []
    ports = serial.tools.list_ports.comports()
    for port in ports:
        com_ports.append(port.device)
    return com_ports

# Function to fetch and update real-time telemetry data
def update_data():
    global current_telemetry, connection
    while True:
        print("connection", connection)
        if connection:
            try:
                # Retrieve specific MAVLink messages
                global_position = connection.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
                attitude = connection.recv_match(type='ATTITUDE', blocking=False)
                vfr_hud = connection.recv_match(type='VFR_HUD', blocking=False)
                raw_imu = connection.recv_match(type='RAW_IMU', blocking=False)  # Gyroscopic and accelerometric data
                msg = connection.recv_match(blocking=True, timeout=1.0)

                if msg:
                    # Process named value messages (sensor data from Arduino)
                    if msg.get_type() == 'NAMED_VALUE_INT':
                        name = msg.name
                        value = msg.value
                        if name in current_telemetry:
                            current_telemetry[name] = value

                        # Clear the terminal (works on most terminals)
                        # print("\033c", end="")
                        
                        # # Print the latest sensor data
                        # print("=== Ultrasonic Sensor Readings ===")
                        # print(f"FRONT: {current_telemetry['FRONT']} cm")
                        # print(f"BACK:  {current_telemetry['BACK']} cm")
                        # print(f"LEFT:  {current_telemetry['LEFT']} cm")
                        # print(f"RIGHT: {current_telemetry['RIGHT']} cm")
                        # print(f"RIGHT: {current_telemetry['GAS']} cm")
                        # print("================================")


                if global_position:
                    # Convert GPS data to degrees
                    lat = global_position.lat / 1e7
                    lon = global_position.lon / 1e7
                    alt = global_position.alt / 1000  # Convert mm to meters
                    current_telemetry["lat"] = lat
                    current_telemetry["lon"] = lon
                    current_telemetry["alt"] = alt
                    
                if attitude:
                    current_telemetry["yaw"] = attitude.yaw
                    current_telemetry["pitch"] = attitude.pitch
                    current_telemetry["roll"] = attitude.roll

                if vfr_hud:
                    current_telemetry["groundspeed"] = vfr_hud.groundspeed
                    current_telemetry["airspeed"] = vfr_hud.airspeed

                if raw_imu:
                    current_telemetry["gyro_x"] = raw_imu.xgyro
                    current_telemetry["gyro_y"] = raw_imu.ygyro
                    current_telemetry["gyro_z"] = raw_imu.zgyro
                    current_telemetry["accel_x"] = raw_imu.xacc
                    current_telemetry["accel_y"] = raw_imu.yacc
                    current_telemetry["accel_z"] = raw_imu.zacc

                # Add front and back sensor data (example values, replace with actual data from MAVLink)
                current_telemetry["front_sensor"] = 50  # Replace with actual front sensor data
                current_telemetry["back_sensor"] = 30   # Replace with actual back sensor data

            except Exception as e:
                print(f"Error in update_data: {e}")
        time.sleep(0.25)

# Start a separate thread to continuously update the drone's data
def start_data_thread():
    data_thread = Thread(target=update_data)
    data_thread.daemon = True
    data_thread.start()

# Create the Flask application
app = Flask(__name__)

# Setup directories
def setup_directories():
    folder_names = ["static/images/bounding", "static/images/segmentation", "static/images/original"]
    for folder_name in folder_names:
        if os.path.exists(folder_name):
            shutil.rmtree(folder_name)
        os.makedirs(folder_name)

# Initialize YOLO models
model_1 = YOLO("train_yolov8nv0.pt")
model_2 = YOLO("train_yolov8n-segv0.pt")

# Video processing functions
def generate_frames(processor=None):
    global camera
    while True:
        success, frame = camera.read()
        if not success:
            print("Failed to read frame")
            # Try to reopen the camera if reading fails
            camera.release()
            camera = cv2.VideoCapture(0)
            continue
            
        try:
            if processor:
                processed_frame = processor(frame)
            else:
                processed_frame = frame
                
            ret, buffer = cv2.imencode('.jpg', processed_frame)
            if not ret:
                continue
                
            frame_bytes = buffer.tobytes()
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
        except Exception as e:
            print(f"Error in generate_frames: {e}")
            continue

def normal(frame):
    return frame

def bounding_box(frame):
    try:
        results = model_1.predict(source=frame, classes=classes, conf=0.25)
        if len(results) > 0:
            result = results[0]
            current_telemetry['processed_1'] = len(result.boxes)
            annotated_frame = result.plot()
            cv2.putText(annotated_frame, "Count: " + str(current_telemetry['processed_1']), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2, cv2.LINE_AA)
            framee['original'] = frame.copy()
            framee['bounding'] = annotated_frame.copy()
            return annotated_frame
    except Exception as e:
        print(f"Error in bounding_box: {e}")
    return frame

def segment(frame):
    try:
        results = model_2.predict(source=frame, classes=classes, conf=0.25)
        if len(results) > 0:
            result = results[0]
            current_telemetry['processed_2'] = len(result.boxes)
            annotated_frame = result.plot()
            cv2.putText(annotated_frame, "Count: " + str(current_telemetry['processed_2']), 
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 0, 0), 2, cv2.LINE_AA)
            
            # Store frames for later saving
            framee['original'] = frame.copy()
            framee['segmentation'] = annotated_frame.copy()
            return annotated_frame
    except Exception as e:
        print(f"Error in segment: {e}")
    return frame

def thermal(frame):
    try:
        return cv2.Canny(frame, 100, 200)
    except Exception as e:
        print(f"Error in thermal: {e}")
        return frame

# Flask routes
@app.route('/video_feed/<version>')
def video_feed(version):
    if version == 'original':
        return Response(generate_frames(normal), mimetype='multipart/x-mixed-replace; boundary=frame')
    elif version == 'processed_1':
        return Response(generate_frames(bounding_box), mimetype='multipart/x-mixed-replace; boundary=frame')
    elif version == 'processed_2':
        return Response(generate_frames(segment), mimetype='multipart/x-mixed-replace; boundary=frame')
    elif version == 'processed_3':
        return Response(generate_frames(thermal), mimetype='multipart/x-mixed-replace; boundary=frame')
    return 'Invalid video version', 400

@app.route('/')
def index():
    return render_template('index_pratham.html')


@app.route("/telemetry")
def get_telemetry():
    global count, count_frame
    count = count + 1
    
    # Use the maximum count between the two detection methods
    current_telemetry['original'] = max(current_telemetry['processed_1'], current_telemetry['processed_2'])
    print("No of people are : ",current_telemetry['original'])
    # Check if we need to save frames (if count is high enough)
    if current_telemetry['original'] >= 3 and framee['original'] is not None:
        print("Saving frames")
        try:
            cv2.imwrite(f'static/images/original/{count_frame}.jpg', framee['original'])
            
            # Generate and save  segmentation box image
            if framee['original'] is not None:
                results = model_2.predict(source=framee['original'], classes=classes, conf=0.25)
                if len(results) > 0:
                    framee['segmentation'] = results[0].plot()
                    cv2.imwrite(f'static/images/segmentation/{count_frame}.jpg', framee['segmentation'])

            # Generate and save bounding box image
            if framee['original'] is not None:
                results = model_1.predict(source=framee['original'], classes=classes, conf=0.25)
                if len(results) > 0:
                    framee['bounding'] = results[0].plot()
                    cv2.imwrite(f'static/images/bounding/{count_frame}.jpg', framee['bounding'])
            
            count_frame += 1
        except Exception as e:
            print(f"Error saving frames: {e}")

    return jsonify(current_telemetry)

@app.route('/scan_ports')
def scan_ports():
    com_ports = scan_com_ports()
    return jsonify({"com_ports": com_ports})

@app.route('/connect', methods=['POST'])
def connect():
    global connection
    com_port = request.json.get('com_port')
    if com_port: 
        try:
            # Close existing connection if any
            if connection:
                connection.close()
                
            connection = mavutil.mavlink_connection(com_port, baud=57600)
            connection.wait_heartbeat()  # Wait for first heartbeat
            
            # Start the telemetry update thread if not already started
            start_data_thread()
            
            return jsonify({"status": f"Connected to {com_port}"})
        except Exception as e:
            return jsonify({"status": f"Failed to connect: {str(e)}"}), 500
    return jsonify({"status": "No COM port provided"}), 400

@app.route('/arm', methods=['POST'])
def arm():
    if connection:
        try:
            connection.mav.command_long_send(
                connection.target_system, connection.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
            return jsonify({"status": "Arming command sent"})
        except Exception as e:
            return jsonify({"status": f"Error arming: {str(e)}"}), 500
    return jsonify({"status": "Not connected to drone"}), 400

@app.route('/disarm', methods=['POST'])
def disarm():
    if connection:
        try:
            connection.mav.command_long_send(
                connection.target_system, connection.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)
            return jsonify({"status": "Disarming command sent"})
        except Exception as e:
            return jsonify({"status": f"Error disarming: {str(e)}"}), 500
    return jsonify({"status": "Not connected to drone"}), 400

if __name__ == '__main__':
    # Setup directories 
    setup_directories()
    
    # Start the Flask application
    app.run(debug=True)