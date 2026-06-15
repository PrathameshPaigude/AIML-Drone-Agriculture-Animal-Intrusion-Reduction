from flask import Flask, render_template, Response, jsonify, request
import cv2
import csv
from datetime import datetime
import math
import shutil
import os
import folium
from pymavlink import mavutil
from threading import Thread, Lock
import time
import serial.tools.list_ports
import tensorflow as tf
from tensorflow.keras.applications.vgg16 import VGG16, preprocess_input, decode_predictions
from tensorflow.keras.preprocessing import image
import numpy as np
import atexit
import queue
import threading

# Initialize camera
camera = None

# Initialize VGG16 model
vgg_model = VGG16(weights='imagenet', include_top=True)
 
# List of animal keywords to detect
animal_keywords = [
    'cat', 'dog', 'horse', 'elephant', 'lion', 'tiger', 'bear', 'monkey', 'zebra',
    'cow', 'sheep', 'goat', 'pig', 'rabbit', 'deer', 'fox', 'wolf', 'bird', 'fish',
    'snake', 'turtle', 'frog', 'mouse', 'rat', 'hamster', 'guinea_pig', 'squirrel',
    'chipmunk', 'beaver', 'otter', 'weasel', 'ferret', 'skunk', 'raccoon', 'panda',
    'koala', 'kangaroo', 'giraffe', 'rhinoceros', 'hippopotamus', 'camel', 'llama',
    'alpaca', 'buffalo', 'bison', 'antelope', 'gazelle', 'impala', 'wildebeest',
    'cheetah', 'leopard', 'jaguar', 'panther', 'lynx', 'bobcat', 'hyena', 'coyote',
    'jackal', 'dingo', 'dhole', 'wolf', 'fox', 'vixen', 'badger', 'wolverine',
    'marten', 'fisher', 'ermine', 'stoat', 'mink', 'polecat', 'mongoose', 'meerkat',
    'suricate', 'aardvark', 'anteater', 'armadillo', 'sloth', 'pangolin', 'hedgehog',
    'porcupine', 'mole', 'shrew', 'bat', 'dolphin', 'whale', 'seal', 'sea_lion',
    'walrus', 'otter', 'beaver', 'platypus', 'echidna', 'kangaroo', 'wallaby',
    'koala', 'wombat', 'possum', 'opossum', 'sloth', 'anteater', 'armadillo',
    'pangolin', 'hedgehog', 'porcupine', 'mole', 'shrew', 'bat', 'dolphin', 'whale',
    'seal', 'sea_lion', 'walrus', 'otter', 'beaver', 'platypus', 'echidna'
]

# Global variable to hold the drone's current telemetry data
current_telemetry = {
    "lat": 0,
    "lon": 0,
    "alt": 0,
    "groundspeed": 0,
    "airspeed": 0,
    "yaw": 0,
    "pitch": 0,
    "roll": 0,
    "gyro_x": 0,
    "gyro_y": 0,
    "gyro_z": 0,
    "accel_x": 0,
    "accel_y": 0,
    "accel_z": 0,
    "front_sensor": 0,  # New field for front sensor distance
    "back_sensor": 0,   # New field for back sensor distance
}

# Global variable for the MAVLink connection
connection = None

map_center = [18.464471, 73.86811]  # Default coordinates
drone_map = folium.Map(location=map_center, zoom_start=15)

# Initialize global variables
count = 0
count_frame = 0
classes = [0]  # Person class
framee = {
    'original': None,
    'bounding': None
}
counts = {
    "original": 0,
    "processed_1": 0,  # animal detection
    "animal_type": "None",
    "confidence": 0,
    "lat": "18.464471",
    "lng": "73.86811",
    "alti": "73.867960"
}

frame_queue = queue.Queue(maxsize=2)
detection_lock = Lock()
last_detection_time = 0
detection_persistence = 2
last_processed_frame = None
last_processed_time = 0
processing_interval = 0.1
camera_lock = Lock()
MAX_RETRIES = 3
CONFIDENCE_THRESHOLD = 0.3  # Lowered from 0.4 to 0.3
MONKEY_CONFIDENCE_THRESHOLD = 0.25  # Lowered from 0.3 to 0.25
GENERAL_CONFIDENCE_THRESHOLD = 0.3  # Lowered from 0.4 to 0.3
FRAME_SIZE = (224, 224)  # Back to original size for better accuracy
PROCESSING_INTERVAL = 0.1  # Back to 0.1 for more stable detection

monkey_keywords = ['monkey', 'gorilla', 'chimpanzee', 'orangutan', 'baboon', 'macaque', 'primate']
detection_history = []
HISTORY_SIZE = 10  # Increased from 5 to 10 frames

# Detection parameters for better persistence
DETECTION_INTERVAL = 0.05  # Reduced from 0.1 to 0.05 for more frequent checks
DETECTION_PERSISTENCE = 5.0  # Increased from 2.0 to 5.0 seconds
last_detection_time = 0
last_detection_label = ""
last_detection_confidence = 0

# Performance optimization parameters
JPEG_QUALITY = 80         # Reduced from 85 to 80

# Function to scan for available COM ports
def scan_com_ports():
    com_ports = []
    ports = serial.tools.list_ports.comports()
    for port in ports:
        com_ports.append(port.device)
    return com_ports

# Function to update the drone's location on the map
def update_map(lat, lon):
    global drone_map

    # Remove previous markers
    for key, value in list(drone_map._children.items()):
        if isinstance(value, folium.map.Marker):
            del drone_map._children[key]

    # Add new marker for the updated location
    folium.Marker([lat, lon], popup="Drone Location").add_to(drone_map)

    # Save the updated map to an HTML file
    drone_map.save("templates/map1.html")

# Function to fetch and update real-time telemetry data
def update_data():
    global current_telemetry, connection
    while True:
        if connection:
            try:
                # Retrieve specific MAVLink messages
                global_position = connection.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
                attitude = connection.recv_match(type='ATTITUDE', blocking=False)
                vfr_hud = connection.recv_match(type='VFR_HUD', blocking=False)
                raw_imu = connection.recv_match(type='RAW_IMU', blocking=False)  # Gyroscopic and accelerometric data

                if global_position:
                    # Convert GPS data to degrees
                    lat = global_position.lat / 1e7
                    lon = global_position.lon / 1e7
                    alt = global_position.alt / 1000  # Convert mm to meters
                    current_telemetry["lat"] = lat
                    current_telemetry["lon"] = lon
                    current_telemetry["alt"] = alt
                    
                    # Update counts dictionary for compatibility with existing code
                    counts["lat"] = str(lat)
                    counts["lng"] = str(lon)
                    counts["alti"] = str(alt)
                    
                    # Update the map with the new coordinates
                    update_map(lat, lon)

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

        # Wait for 1 second before fetching the next data
        time.sleep(1)

# Start a separate thread to continuously update the drone's data
def start_data_thread():
    data_thread = Thread(target=update_data)
    data_thread.daemon = True
    data_thread.start()

# Setup for circle points for simulation
points = [("18.463613", "73.868195")]
radius = 0.0006
num_points = 200
circle_points = []
for (cx, cy) in points:
    for i in range(num_points):
        angle = 2 * math.pi * i / num_points
        x = float(cx) + radius * math.cos(angle)
        y = float(cy) + radius * math.sin(angle)
        circle_points.append((str(x), str(y)))

# Create the Flask application
app = Flask(__name__)

# Setup directories
def setup_directories():
    folder_names = ["static/images/bounding", "static/images/original"]
    for folder_name in folder_names:
        try:
            # Create parent directories if they don't exist
            os.makedirs("static/images", exist_ok=True)
            
            if os.path.exists(folder_name):
                # Try to remove directory and its contents
                shutil.rmtree(folder_name, ignore_errors=True)
            
            # Create the directory
            os.makedirs(folder_name, exist_ok=True)
        except Exception as e:
            print(f"Error handling directory {folder_name}: {e}")
            continue

# CSV logging setup
csv_file = "people_count.csv"
def setup_csv():
    with open(csv_file, mode='w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["Time", "Animal Detected", "Animal Type", "Confidence", "Location"])

def log_data():
    with open(csv_file, mode='a', newline='') as file:
        writer = csv.writer(file)
        writer.writerow([
            datetime.now(),
            "Yes" if counts['processed_1'] > 0 else "No",
            counts.get('animal_type', 'None'),
            counts.get('confidence', 0),
            f"Long:{counts['lng']},Lat:{counts['lat']}"
        ])

# Video processing functions
def get_camera():
    global camera
    with camera_lock:
        if camera is None or not camera.isOpened():
            for attempt in range(MAX_RETRIES):
                try:
                    camera = cv2.VideoCapture(0)
                    if camera.isOpened():
                        # Set camera properties for better stability
                        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                        camera.set(cv2.CAP_PROP_FPS, 30)
                        camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                        camera.set(cv2.CAP_PROP_AUTOFOCUS, 1)
                        camera.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
                        print("Camera initialized successfully")
                        return camera
                except Exception as e:
                    print(f"Camera initialization attempt {attempt + 1} failed: {e}")
                    if camera is not None:
                        camera.release()
                    camera = None
                    time.sleep(1)
            raise Exception("Failed to initialize camera after multiple attempts")
    return camera

def generate_frames(processor=None):
    global last_processed_frame, last_processed_time
    
    while True:
        try:
            camera = get_camera()
            success, frame = camera.read()
            if not success:
                print("Failed to read frame, attempting to reconnect...")
                camera.release()
                camera = None
                time.sleep(1)
                continue
            
            # Process frame if processor is provided
            if processor:
                current_time = time.time()
                if current_time - last_processed_time >= PROCESSING_INTERVAL:
                    processed_frame = processor(frame)
                    last_processed_frame = processed_frame
                    last_processed_time = current_time
                else:
                    processed_frame = last_processed_frame if last_processed_frame is not None else frame
            else:
                processed_frame = frame
            
            # Optimize frame for streaming
            ret, buffer = cv2.imencode('.jpg', processed_frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if not ret:
                continue
            
            frame_bytes = buffer.tobytes()
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
            
            time.sleep(0.02)  # Increased to ~50 FPS
            
        except Exception as e:
            print(f"Error in generate_frames: {e}")
            time.sleep(1)
            continue

def normal(frame):
    return frame

def bounding_box(frame):
    try:
        results = model_1.predict(source=frame, classes=classes, conf=0.25)
        if len(results) > 0:
            result = results[0]
            counts['processed_1'] = len(result.boxes)
            annotated_frame = result.plot()
            cv2.putText(annotated_frame, "Count: " + str(counts['processed_1']), 
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2, cv2.LINE_AA)
            return annotated_frame
    except Exception as e:
        print(f"Error in bounding_box: {e}")
    return frame

def thermal(frame):
    try:
        return cv2.Canny(frame, 100, 200)
    except Exception as e:
        print(f"Error in thermal: {e}")
        return frame

def animal_detection(frame):
    global last_detection_time, last_detection_label, last_detection_confidence
    
    try:
        current_time = time.time()
        
        # Check if we should perform new detection
        if current_time - last_detection_time >= DETECTION_INTERVAL:
            # Resize frame to VGG16 input size
            img = cv2.resize(frame, FRAME_SIZE)
            
            # Apply basic image enhancement
            img = cv2.convertScaleAbs(img, alpha=1.1, beta=5)
            
            # Convert to RGB and preprocess
            img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            img = image.img_to_array(img)
            img = np.expand_dims(img, axis=0)
            img = preprocess_input(img)
            
            # Get VGG16 predictions
            preds = vgg_model.predict(img, verbose=0)
            decoded_preds = decode_predictions(preds, top=5)[0]
            
            # Check if any of the top predictions are animals
            animal_detected = False
            animal_label = ""
            confidence = 0.0
            is_monkey = False
            
            # First check specifically for monkeys with lower threshold
            for _, label, score in decoded_preds:
                if any(monkey in label.lower() for monkey in monkey_keywords):
                    if score > MONKEY_CONFIDENCE_THRESHOLD:
                        animal_detected = True
                        animal_label = f"{label} ({score:.2f})"
                        confidence = score
                        is_monkey = True
                        break
            
            # If no monkey detected, check for other animals
            if not animal_detected:
                for _, label, score in decoded_preds:
                    if any(animal in label.lower() for animal in animal_keywords):
                        if score > GENERAL_CONFIDENCE_THRESHOLD:
                            animal_detected = True
                            animal_label = f"{label} ({score:.2f})"
                            confidence = score
                            break
            
            # Update detection history
            detection_history.append(animal_detected)
            if len(detection_history) > HISTORY_SIZE:
                detection_history.pop(0)
            
            # Use majority voting from history for more stable detection
            if sum(detection_history) >= (HISTORY_SIZE // 3):  # Changed from 2 to 3 for more lenient voting
                animal_detected = True
                last_detection_time = current_time
                last_detection_label = animal_label
                last_detection_confidence = confidence
        
        # Check if we should maintain the last detection
        if current_time - last_detection_time <= DETECTION_PERSISTENCE:
            animal_detected = True
            animal_label = last_detection_label
            confidence = last_detection_confidence
        
        # Draw results on frame
        if animal_detected:
            # Draw bounding box
            h, w = frame.shape[:2]
            cv2.rectangle(frame, (0, 0), (w, h), (0, 255, 0), 2)
            
            # Add semi-transparent overlay for better visibility
            overlay = frame.copy()
            cv2.rectangle(overlay, (0, 0), (w, h), (0, 255, 0), -1)
            cv2.addWeighted(overlay, 0.1, frame, 0.9, 0, frame)
            
            # Draw detection info with enhanced visibility
            cv2.putText(frame, f"Animal: {animal_label}", 
                       (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            cv2.putText(frame, f"Confidence: {confidence:.2f}", 
                       (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            
            # Add special indicator for monkey detection
            if is_monkey:
                cv2.putText(frame, "MONKEY DETECTED!", 
                           (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            
            counts['processed_1'] = 1
            counts['animal_type'] = animal_label
            counts['confidence'] = confidence
            print(f"Animal detected: {animal_label} with confidence {confidence:.2f}")
        else:
            counts['processed_1'] = 0
            counts['animal_type'] = "None"
            counts['confidence'] = 0
            print("No animal detected in frame")
            
        return frame
    except Exception as e:
        print(f"Error in animal_detection: {e}")
        return frame

# Flask routes
@app.route('/video_feed/<version>')
def video_feed(version):
    if version == 'original':
        return Response(generate_frames(normal), mimetype='multipart/x-mixed-replace; boundary=frame')
    elif version == 'processed_1':
        return Response(generate_frames(animal_detection), mimetype='multipart/x-mixed-replace; boundary=frame')
    elif version == 'processed_3':
        return Response(generate_frames(thermal), mimetype='multipart/x-mixed-replace; boundary=frame')
    return 'Invalid video version', 400

@app.route('/')
def index():
    return render_template('index_pratham.html')

@app.route('/get_counts')
def get_counts(): 
    global count, count_frame
    count = count + 1
    
    # Use the animal detection count
    counts['original'] = counts['processed_1']
    
    # Check if we need to save frames (if animal is detected)
    if counts['original'] >= 1 and framee['original'] is not None:
        try:
            cv2.imwrite(f'static/images/original/{count_frame}.jpg', framee['original'])
            count_frame += 1
            log_data()
        except Exception as e:
            print(f"Error saving frames: {e}")
    
    # If connected to a drone, use real coordinates, otherwise use simulated ones
    if connection and current_telemetry["lat"] != 0:
        return {
            "original": counts['original'],
            "processed_1": counts['processed_1'],
            "lat": str(current_telemetry["lat"]),
            "lng": str(current_telemetry["lon"]),
            "alt": str(current_telemetry["alt"])
        }
    else:
        # Use simulated coordinates
        return {
            "original": counts['original'],
            "processed_1": counts['processed_1'],
            "lat": circle_points[count % 200][0],
            "lng": circle_points[count % 200][1]
        }

@app.route('/map')
def map_view():
    return render_template('map1.html')

@app.route('/get_drone_data')
def get_drone_data():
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

@app.route('/refresh_telemetry')
def refresh_telemetry():
    if connection:
        try:
            # Request fresh telemetry data
            connection.mav.request_data_stream_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                10,  # Hz
                1    # Start
            )
            return jsonify({"status": "Telemetry refresh requested"})
        except Exception as e:
            return jsonify({"status": f"Error refreshing telemetry: {str(e)}"}), 500
    return jsonify({"status": "Not connected to drone"}), 400

@app.route('/update_map')
def update_map():
    if connection:
        try:
            # Get latest position
            global_position = connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1.0)
            if global_position:
                lat = global_position.lat / 1e7
                lon = global_position.lon / 1e7
                return jsonify({
                    "status": "success",
                    "lat": lat,
                    "lon": lon
                })
        except Exception as e:
            return jsonify({"status": f"Error updating map: {str(e)}"}), 500
    return jsonify({"status": "Not connected to drone"}), 400

def cleanup():
    global camera
    if camera is not None:
        camera.release()
        print("Camera released")

if __name__ == '__main__':
    print("Starting application...")
    # Setup directories and CSV file
    setup_directories()
    setup_csv()
    
    print("Initializing camera...")
    # Initialize camera at startup
    get_camera()
    
    print("Starting Flask server...")
    # Start the Flask application
    app.run(debug=True, threaded=True, host='0.0.0.0', port=5000)
    print("Server started at http://localhost:5000")