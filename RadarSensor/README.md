# Radar System
Radar sensor specs: Infineon BGT60TR13C

Link: https://www.infineon.com/part/BGT60TR13C

Core Principle: 
📡 The Core Principle: FMCW Radar

Unlike a simple pulse radar that just sends out a burst of energy and waits for a return, the BGT60TR13C continuously transmits a signal whose frequency changes over time. This specific type of signal is called a "chirp".

    Transmit a Chirp: The sensor's single transmitting antenna (Tx) sends out a 60 GHz signal that linearly increases in frequency (like a rising musical note) over a very short period.

    Receive the Echo: The signal travels, hits an object (like a hand or a person), and reflects back. The three receiving antennas (Rx) on the chip capture this returning echo.

    Mix and Compare: The crucial step happens here. The sensor's internal circuitry "mixes" the signal it is currently transmitting with the received echo. Because the echo took time to travel to the object and back, its frequency will be slightly different (lower) than the transmit signal's frequency at the moment of reception. This difference is called the Intermediate Frequency (IF) or beat frequency.

📊 From Signal to Information

The sensor doesn't do all the heavy lifting. It converts this IF signal into digital data and sends it to an external processor (like a microcontroller). That processor then runs algorithms (often using FFT—Fast Fourier Transform) to decode the data.

Here is how the three key pieces of information are derived:

    Distance (Range): The frequency difference (IF) is directly proportional to how long the signal took to return. A larger frequency difference means the object is farther away.

    Speed (Velocity): The sensor sends multiple chirps in a "frame." If the object is moving, the phase of the echo will shift slightly from one chirp to the next. This shift is the Doppler effect, and by analyzing it across multiple chirps, the sensor calculates the object's velocity.

    Angle (Direction): This is where the BGT60TR13C's three receiving antennas come in. Because the antennas are in an L-shaped arrangement, a signal from an object off to the side will arrive at each antenna at slightly different times. By comparing the phase differences between the signals received at each antenna, the processor can calculate the object's horizontal and vertical angle relative to the sensor.

⚙️ What Makes This Chip Special?

The BGT60TR13C integrates all this complex radio frequency and analog circuitry into a tiny package. Its key features include:

    Antennas in Package (AIP): The antennas are built right into the chip, simplifying design for manufacturers.

    Autonomous Operation: An internal Finite-State Machine (FSM) can handle the timing of chirps and data collection without constant supervision from the main processor, which saves power.

    High Resolution: Its wide bandwidth (>5 GHz) allows it to distinguish objects that are as close as ~3 cm apart, and its high sensitivity can detect movements as small as a fraction of a millimeter (like a heartbeat or a finger gesture).

In short, your intuition was right about the echo, but the FMCW method allows this tiny sensor to measure far more than just presence—it measures range, velocity, and angle with high precision.