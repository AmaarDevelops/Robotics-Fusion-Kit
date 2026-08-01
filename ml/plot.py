import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

# 1. Load the data
df = pd.read_csv('../data/fusion_log.csv')

# 2. Calculate the "Ground Truth Error" (The Label)
df['pitch_error'] = np.abs(df['true_pitch'] - df['ekf_pitch'])

# 3. Define the 'Disturbance' (Feature)
# We calculate how far we are from 1.0G (gravity)
df['g_deviation'] = np.abs(df['a_norm'] - 1.0)

# 4. Visualization: See how Error tracks with Deviation
fig, ax1 = plt.subplots(figsize=(12, 6))

ax1.set_xlabel('Time (s)')
ax1.set_ylabel('Pitch Error (rad)', color='tab:red')
ax1.plot(df['time'], df['pitch_error'], color='tab:red', label='EKF Error')

ax2 = ax1.twinx()
ax2.set_ylabel('G-Force Deviation', color='tab:blue')
ax2.plot(df['time'], df['g_deviation'], color='tab:blue', alpha=0.5, label='Kick Force')

plt.title('Why the EKF Fails: Error vs. Disturbance')

plt.show()
