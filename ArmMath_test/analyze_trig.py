import re
import matplotlib.pyplot as plt
import numpy as np

def parse_trig_data(file_path):
    angles = []
    sines = []
    cosines = []
    
    # Pattern to match: sin(-32768) = -29898, cos(-32768) = 32766
    pattern = r"sin\((-?\d+)\)\s*=\s*(-?\d+),\s*cos\((-?\d+)\)\s*=\s*(-?\d+)"
    
    with open(file_path, 'r') as f:
        for line in f:
            match = re.search(pattern, line)
            if match:
                angle = int(match.group(1))
                sin_val = int(match.group(2))
                cos_val = int(match.group(4))
                
                angles.append(angle)
                sines.append(sin_val)
                cosines.append(cos_val)
                
    return np.array(angles), np.array(sines), np.array(cosines)

def plot_trig_data(file_path):
    angles, sines, cosines = parse_trig_data(file_path)
    
    if len(angles) == 0:
        print("No data parsed. Check the file format.")
        return

    # Create a figure with two subplots
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 10))
    
    # 1. Plot raw integer values
    ax1.plot(angles, sines, label='Sine (raw)', marker='.', markersize=2, linestyle='none')
    ax1.plot(angles, cosines, label='Cosine (raw)', marker='.', markersize=2, linestyle='none')
    ax1.set_title('Raw Integer Trig Values')
    ax1.set_xlabel('Angle (integer)')
    ax1.set_ylabel('Value (integer)')
    ax1.legend()
    ax1.grid(True)
    
    # 2. Treat as signed Q15
    # Q15 value = Integer / 32768.0
    q15_sines = sines / 32768.0
    q15_cosines = cosines / 32768.0
    # Assuming angles are also Q15 where -32768 to 32767 maps to -1.0 to 0.9999 (could represent -PI to PI)
    q15_angles = angles / 32768.0
    
    ax2.plot(q15_angles, q15_sines, label='Sine (Q15)', marker='.', markersize=2, linestyle='none')
    ax2.plot(q15_angles, q15_cosines, label='Cosine (Q15)', marker='.', markersize=2, linestyle='none')
    ax2.set_title('Q15 Normalized Trig Values')
    ax2.set_xlabel('Angle (normalized -1 to 1)')
    ax2.set_ylabel('Value (-1.0 to 1.0)')
    ax2.legend()
    ax2.grid(True)
    
    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    plot_trig_data('arm_trig.txt')
