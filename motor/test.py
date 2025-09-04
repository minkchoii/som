# Import the subprocess module to run external commands, and time
import subprocess
import time
import sys

# --- Configuration ---
# The absolute path to the gpioset application
GPIOSET_PATH = '/usr/bin/gpioset'
# The name of the GPIO chip for the 40-pin header
CHIP = 'gpiochip4' 

# --- GPIO Pin Definitions (BCM numbering) ---
motor_a_back_pin = 27
motor_a_front_pin = 17
motor_b_back_pin = 23
motor_b_front_pin = 24

def set_motor_pins(a_back, a_front, b_back, b_front):
    """
    Constructs and runs a gpioset command to set the state of all four motor pins.
    """
    try:
        # Format the pin states for the command line, e.g., "17=1"
        pin_args = [
            f"{motor_a_back_pin}={a_back}",
            f"{motor_a_front_pin}={a_front}",
            f"{motor_b_back_pin}={b_back}",
            f"{motor_b_front_pin}={b_front}",
        ]
        
        # The full command to execute, e.g., ['/usr/bin/gpioset', 'gpiochip4', '17=1', '27=0', ...]
        command = [GPIOSET_PATH, CHIP] + pin_args
        
        # Execute the command. check=True will raise an error if the command fails.
        subprocess.run(command, check=True)
        
    except FileNotFoundError:
        print(f"ERROR: The command '{GPIOSET_PATH}' was not found.", file=sys.stderr)
        sys.exit(1)
    except subprocess.CalledProcessError as e:
        print(f"ERROR: The gpioset command failed with exit code {e.returncode}.", file=sys.stderr)
        print("This is likely a permissions issue. Please run this script with 'sudo'.", file=sys.stderr)
        sys.exit(1)

def run_motors():
    """
    Runs the motor sequence at full speed by calling the gpioset application.
    """
    print("\nStarting motor sequence...")

    # --- Motor A Sequence ---
    print("Motor A: Backward")
    set_motor_pins(a_back=1, a_front=0, b_back=0, b_front=0)
    time.sleep(1)

    print("Motor A: Forward")
    set_motor_pins(a_back=0, a_front=1, b_back=0, b_front=0)
    time.sleep(1)

    # --- Motor B Sequence ---
    print("Motor B: Backward")
    set_motor_pins(a_back=0, a_front=0, b_back=1, b_front=0)
    time.sleep(1)

    print("Motor B: Forward")
    set_motor_pins(a_back=0, a_front=0, b_back=0, b_front=1)
    time.sleep(1)
    
    print("Motor sequence finished.")

# --- Main Execution ---
try:
    print("Starting motor control script. Press CTRL+C to exit.")
    # --- Main Execution Loop ---
    while True:
        run_motors()
        print("Restarting sequence..")

except KeyboardInterrupt:
    print("\nExiting program and turning off all motor pins.")
    # --- Cleanup ---
    # Ensure all pins are set to LOW (0) when the script is stopped.
    set_motor_pins(0, 0, 0, 0)

