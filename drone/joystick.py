import os
import folium
from flask import Flask, render_template, jsonify, request
from pymavlink import mavutil
from threading import Thread
import time

# Initialize the Flask application
app = Flask(__name__)

# Hardcoded COM port
COM_PORT = 'COM6'
BAUD_RATE = 57600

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
}

# Global variable for the MAVLink connection
connection = None

# Global variables for joystick control
joystick_data = {
    "yaw": 0,
    "pitch": 0,
    "roll": 0,
    "throttle": 0,
}

# Initialize the map with a default location (0, 0)
map_center = [0, 0]  # Default coordinates (0, 0)
drone_map = folium.Map(location=map_center, zoom_start=15)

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

            except Exception as e:
                print(f"Error: {e}")

        # Wait for 1 second before fetching the next data
        time.sleep(1)

# Function to send joystick control commands to the drone
def send_joystick_commands():
    global connection, joystick_data
    while True:
        if connection:
            try:
                # Send RC channels override command
                connection.mav.rc_channels_override_send(
                    connection.target_system,
                    connection.target_component,
                    int(joystick_data["roll"] * 500 + 1500),  # Roll
                    int(joystick_data["pitch"] * 500 + 1500),  # Pitch
                    int(joystick_data["throttle"] * 500 + 1500),  # Throttle
                    int(joystick_data["yaw"] * 500 + 1500),  # Yaw
                    0, 0, 0, 0  # Unused channels
                )
            except Exception as e:
                print(f"Error sending joystick commands: {e}")
        time.sleep(0.1)  # Send commands every 100ms

# Start a separate thread to continuously update the drone's data
def start_data_thread():
    data_thread = Thread(target=update_data)
    data_thread.daemon = True
    data_thread.start()

# Start a separate thread to send joystick commands
def start_joystick_thread():
    joystick_thread = Thread(target=send_joystick_commands)
    joystick_thread.daemon = True
    joystick_thread.start()

# Flask route to serve the dashboard with flight data and map
@app.route('/')
def index():
    return render_template('index1.html')

# Flask route to get real-time drone data as JSON
@app.route('/get_drone_data')
def get_drone_data():
    return jsonify(current_telemetry)

# Flask route to serve the map
@app.route('/map')
def map_view():
    return render_template('map1.html')

# Flask route to connect to the hardcoded COM4 port
@app.route('/connect', methods=['POST'])
def connect():
    global connection
    try:
        connection = mavutil.mavlink_connection(COM_PORT, baud=BAUD_RATE)
        connection.wait_heartbeat()  # Wait for the first heartbeat to confirm connection
        return jsonify({"status": f"Connected to {COM_PORT}"})
    except Exception as e:
        return jsonify({"status": f"Failed to connect to {COM_PORT}: {str(e)}"}), 500

# Flask route to arm the drone
@app.route('/arm', methods=['POST'])
def arm():
    if connection:
        connection.mav.command_long_send(
            connection.target_system, connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        return jsonify({"status": "Arming command sent"})
    return jsonify({"status": "Not connected to drone"}), 400

# Flask route to disarm the drone
@app.route('/disarm', methods=['POST'])
def disarm():
    if connection:
        connection.mav.command_long_send(
            connection.target_system, connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)
        return jsonify({"status": "Disarming command sent"})
    return jsonify({"status": "Not connected to drone"}), 400

# Flask route to update joystick data
@app.route('/update_joystick', methods=['POST'])
def update_joystick():
    global joystick_data
    data = request.json
    joystick_data["yaw"] = data.get("yaw", 0)
    joystick_data["pitch"] = data.get("pitch", 0)
    joystick_data["roll"] = data.get("roll", 0)
    joystick_data["throttle"] = data.get("throttle", 0)
    return jsonify({"status": "Joystick data updated"})

# Start the data update thread when the Flask app starts
if __name__ == '__main__':
    start_data_thread()
    start_joystick_thread()
    app.run(debug=True, use_reloader=False)  # Start the Flask app