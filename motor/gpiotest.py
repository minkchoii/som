# Import the standard gpiod library and time
import gpiod
import time
import sys

# --- Configuration ---
# Chip name for the 40-pin header on RPi 5, found via "sudo gpioinfo"
CHIP = 'gpiochip4' 
# BCM pin number to test
PIN_TO_TEST = 17

# --- Main Execution ---
# We use a 'with' block to ensure GPIO resources are automatically released on exit.
try:
    # Request control of the GPIO chip
    with gpiod.Chip(CHIP) as chip:
        # Get the line object for the specific pin
        line = chip.get_line(PIN_TO_TEST)
        
        # Request the line for output, starting it at LOW (0)
        line.request(consumer='gpio-test', type=gpiod.LINE_REQ_DIR_OUT, default_vals=[0])
        
        print(f"Testing BCM pin {PIN_TO_TEST} on {CHIP}...")
        
        # --- Turn Pin ON ---
        print(f"Setting pin {PIN_TO_TEST} HIGH for 5 seconds.")
        line.set_value(1) # Set pin to HIGH
        
        # Keep the pin on for 5 seconds
        time.sleep(5)
        
        # --- Turn Pin OFF ---
        print(f"Setting pin {PIN_TO_TEST} LOW.")
        line.set_value(0) # Set pin to LOW

        print("Test finished.")

except Exception as e:
    print(f"\nAn error occurred: {e}", file=sys.stderr)
    print(f"Please ensure the chip name '{CHIP}' is correct and run with 'sudo'.", file=sys.stderr)


