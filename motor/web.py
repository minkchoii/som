#!/usr/bin/env python3
import http.server
import socketserver
import subprocess
import os
from urllib.parse import urlparse
import socket

# --- Configuration ---
PORT = 9000
GPIOSET_PATH = '/usr/bin/gpioset'
CHIP = 'gpiochip4'

# BCM Pin Definitions
motor_a_front_pin = 17
motor_a_back_pin = 27
motor_b_front_pin = 24
motor_b_back_pin = 23

# --- HTML, CSS (Tailwind), and JavaScript for the Web UI ---
# This is all embedded in the Python script for simplicity.
HTML_CONTENT = f"""
<!DOCTYPE html>
<html lang="en" class="h-full bg-gray-900 text-white">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
    <title>Pi Rover Control</title>
    <script src="https://cdn.tailwindcss.com"></script>
    <style>
        /* Prevent text selection and callout menus on mobile */
        body, .control-button {{
            -webkit-user-select: none;
            -moz-user-select: none;
            -ms-user-select: none;
            user-select: none;
            -webkit-tap-highlight-color: transparent;
        }}
        /* Ensure the app feels fullscreen */
        html, body {{
            height: 100%;
            overflow: hidden;
        }}
    </style>
</head>
<body class="h-full flex items-center justify-center p-4">

    <div class="grid grid-cols-3 grid-rows-3 gap-4 w-full h-full max-w-md max-h-md aspect-square">
        
        <!-- Row 1 -->
        <button id="forward-left" class="control-button bg-gray-800 rounded-2xl active:bg-blue-600 flex items-center justify-center">
            <svg class="w-1/2 h-1/2 transform -rotate-45" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M5 10l7-7m0 0l7 7m-7-7v18"></path></svg>
        </button>
        <button id="forward" class="control-button bg-gray-800 rounded-2xl active:bg-blue-600 flex items-center justify-center">
            <svg class="w-1/2 h-1/2" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M5 10l7-7m0 0l7 7m-7-7v18"></path></svg>
        </button>
        <button id="forward-right" class="control-button bg-gray-800 rounded-2xl active:bg-blue-600 flex items-center justify-center">
            <svg class="w-1/2 h-1/2 transform rotate-45" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M5 10l7-7m0 0l7 7m-7-7v18"></path></svg>
        </button>

        <!-- Row 2 -->
        <button id="spin-left" class="control-button bg-gray-800 rounded-2xl active:bg-blue-600 flex items-center justify-center">
            <svg class="w-1/2 h-1/2" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M15 15l-6 6m0 0l-6-6m6 6V9a6 6 0 0112 0v3"></path></svg>
        </button>
        <div class="bg-gray-900"></div> <!-- Center Spacer -->
        <button id="spin-right" class="control-button bg-gray-800 rounded-2xl active:bg-blue-600 flex items-center justify-center">
            <svg class="w-1/2 h-1/2" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M9 15l6 6m0 0l6-6m-6 6V9a6 6 0 00-12 0v3"></path></svg>
        </button>

        <!-- Row 3 -->
        <button id="backward-left" class="control-button bg-gray-800 rounded-2xl active:bg-blue-600 flex items-center justify-center">
            <svg class="w-1/2 h-1/2 transform rotate-45" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M19 14l-7 7m0 0l-7-7m7 7V3"></path></svg>
        </button>
        <button id="backward" class="control-button bg-gray-800 rounded-2xl active:bg-blue-600 flex items-center justify-center">
            <svg class="w-1/2 h-1/2" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M19 14l-7 7m0 0l-7-7m7 7V3"></path></svg>
        </button>
        <button id="backward-right" class="control-button bg-gray-800 rounded-2xl active:bg-blue-600 flex items-center justify-center">
            <svg class="w-1/2 h-1/2 transform -rotate-45" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M19 14l-7 7m0 0l-7-7m7 7V3"></path></svg>
        </button>
        
    </div>

    <script>
        // Function to send a move command to the server
        function sendMoveCommand(direction) {{
            // Use fetch to send a GET request. We don't need to handle the response.
            // 'keepalive' ensures the request is sent even if the page is closing.
            fetch(`/move/${{direction}}`, {{ method: 'GET', keepalive: true }})
                .catch(error => console.error('Error:', error));
        }}

        // Add event listeners to all control buttons
        document.querySelectorAll('.control-button').forEach(button => {{
            const direction = button.id;

            // When a button is pressed down (mouse or touch)
            const startMove = (e) => {{
                e.preventDefault(); // Prevent default actions like scrolling or zooming
                sendMoveCommand(direction);
            }};

            // When a button is released
            const stopMove = (e) => {{
                e.preventDefault();
                sendMoveCommand('stop');
            }};
            
            // Mouse events
            button.addEventListener('mousedown', startMove);
            button.addEventListener('mouseup', stopMove);
            button.addEventListener('mouseleave', stopMove); // Stop if mouse leaves button while pressed

            // Touch events for mobile
            button.addEventListener('touchstart', startMove, {{ passive: false }});
            button.addEventListener('touchend', stopMove);
            button.addEventListener('touchcancel', stopMove);
        }});
    </script>
</body>
</html>
"""

# --- Python Web Server and GPIO Logic ---

class GpioRequestHandler(http.server.SimpleHTTPRequestHandler):
    """A custom request handler to process web requests and control GPIO."""
    
    def do_GET(self):
        """Handle GET requests from the web browser."""
        
        parsed_path = urlparse(self.path)
        
        # If the request is for the main page, serve the HTML content
        if parsed_path.path == '/':
            self.send_response(200)
            self.send_header("Content-type", "text/html")
            self.end_headers()
            self.wfile.write(HTML_CONTENT.encode('utf-8'))
            return

        # If the request is a move command
        if parsed_path.path.startswith('/move/'):
            direction = parsed_path.path.split('/')[-1]
            self.execute_gpio_command(direction)
            self.send_response(200)
            self.send_header("Content-type", "text/plain")
            self.end_headers()
            self.wfile.write(f"Command '{direction}' executed.".encode('utf-8'))
            return
            
        # For any other request, return a 404
        self.send_error(404, "File Not Found")

    def execute_gpio_command(self, direction: str):
        """Translate direction string into a gpioset command and execute it."""
        a_f, a_b, b_f, b_b = 0, 0, 0, 0 # Default to stop

        if direction == 'forward':         a_f, b_f = 1, 1
        elif direction == 'backward':      a_b, b_b = 1, 1
        elif direction == 'forward-left':  b_f = 1
        elif direction == 'forward-right': a_f = 1
        elif direction == 'backward-left': b_b = 1
        elif direction == 'backward-right':a_b = 1
        elif direction == 'spin-left':     a_b, b_f = 1, 1
        elif direction == 'spin-right':    a_f, b_b = 1, 1
        # 'stop' command uses the default (0,0,0,0)

        pin_args = [
            f"{motor_a_front_pin}={a_f}", f"{motor_a_back_pin}={a_b}",
            f"{motor_b_front_pin}={b_f}", f"{motor_b_back_pin}={b_b}",
        ]
        command = [GPIOSET_PATH, CHIP] + pin_args
        
        try:
            subprocess.run(command, check=True)
        except Exception as e:
            print(f"Error executing gpioset command: {e}")

def main():
    # Ensure the script is run with root privileges
    if os.geteuid() != 0:
        print("This script requires root privileges to control GPIO.", file=sys.stderr)
        print("Please run with 'sudo python3 web_control.py'", file=sys.stderr)
        sys.exit(1)

    # Find the local IP address to display to the user
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        local_ip = s.getsockname()[0]
        s.close()
    except Exception:
        local_ip = "127.0.0.1" 

    # --- FIX: Bind to '0.0.0.0' to accept connections on all network interfaces ---
    server_address = (local_ip, PORT)
    
    # Set up and start the web server
    with socketserver.TCPServer(server_address, GpioRequestHandler) as httpd:
        print("--- Raspberry Pi Web Controller ---")
        print(f"Connect your mobile device to the same Wi-Fi network.")
        print(f"Open a web browser and go to: http://{local_ip}:{PORT}")
        print("Press Ctrl+C to stop the server.")
        
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\nShutting down server...")
            # Ensure motors are stopped on exit
            subprocess.run([GPIOSET_PATH, CHIP, f"{motor_a_front_pin}=0", f"{motor_a_back_pin}=0", f"{motor_b_front_pin}=0", f"{motor_b_back_pin}=0"])
            httpd.server_close()

if __name__ == "__main__":
    main()

