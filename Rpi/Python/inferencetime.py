import pickle
import numpy as np
import time

# Load the Random Forest model from a .pkl file
model_path = "Thesis/Models/RF/RF_noise_9input_selected_data_2025_05_21_23_22.pkl"  # Replace with your actual file path
model_path_tree = "Thesis/Models/Tree/DecisionTree_9input_movement_2025_05_21_00_25.pkl"  # Replace with your actual file path
with open(model_path, "rb") as f:
    model = pickle.load(f)

with open(model_path_tree, "rb") as f:
    model_tree = pickle.load(f)

# Create a sample input for prediction
# Replace 10 with the actual number of features your model expects

# Warm-up run (to avoid cold-start artifacts)
sample_input = np.random.rand(1,9)
_ = model.predict(sample_input)
_ = model_tree.predict(sample_input)

# Measure inference time

total_sum=0
n=10000
for _ in range(n):
    sample_input = np.random.rand(1,9)
    start_time = time.perf_counter()
    _ = model.predict(sample_input)
    _ = model_tree.predict(sample_input)
    end_time = time.perf_counter()

    # Convert seconds to microseconds
    inference_time_us = (end_time - start_time) * 1e6
    total_sum+=inference_time_us

print(f"Inference time: {total_sum/n:.4f} microseconds")
