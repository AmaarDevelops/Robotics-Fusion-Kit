import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from sklearn.neural_network import MLPRegressor



df = pd.read_csv('../data/ekf_hard_switch.csv')


# Features : Accel Norm and Gyro Rate
x = df[['a_norm','gyro_x']].values

# Label : 1.0 if deviation is low (safe), 0.0 if high (kick)

y = (np.abs(df['a_norm'] - 1.0) < 0.5).astype(float)

# Tiny Neural netwok training (2 layers, 4 neurons)
# Small enough to run on a microcontroller

mlp = MLPRegressor(hidden_layer_sizes=(4,4),activation='relu',max_iter=2000)
mlp.fit(x,y)


print("AI Model Trained.")

# These are the numbers (weights) we will put into C simulation
print("Layer 1 Weights:", mlp.coefs_[0])
print("Layer 1 Biases:", mlp.intercepts_[0])





