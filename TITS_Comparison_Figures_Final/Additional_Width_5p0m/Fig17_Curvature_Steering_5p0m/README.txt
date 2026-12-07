Fig17_Curvature_Steering_5p0m
Purpose: Curvature Steering 5p0m
Batch: public_replay_20261126_191356_b2849cb4; native 8405fa59ca0a261e7c591e892d4a818b9b89a32b65d6051d2c4ece0d3da22455; public b2849cb497e56e11e0be45fcfb85d1dccee417175dd066fd640f4d067b0ba64b.
Model order: PSRO, HA-NMPC, mCMA-ES-SF, I-RRT, CCDDE-IMCTAs, TT-HA*, DMU-EFS-Park
Width(s): 5.0. Representative seed: 2
Run in MATLAB R2023b or newer: plot_Fig17_Curvature_Steering_5p0m
This folder is self-contained. No original model code, absolute source path, preloaded workspace, planner, or controller is required.
Statistics: computation includes all executed trials; path metrics require SpatialPassed; reference duration requires TimePassed; tracking metrics include every attempted track with finite saved measurements. Error bars are sample SD; N<2 has no estimable SD. Zero SD for identical deterministic outputs is retained.
The metric-specific eligible/valid N, full-process failures and missing counts are in data/statistics.csv (summary figures) or the root summary; profile figures contain actual saved rows.
Axes: Parking aisle width (m), physical units in labels; time sequences use original seconds without rescaling. Geometry axes are equal aspect and common ranges.
Data: data/input_data.mat is the immutable plotting input; *_data.mat and *_data.csv export the actual plotting data. Each CSV series is identified by model, width, seed and series name. data_source.json identifies original records and hashes.
All methods use the same saved Seed 2 condition. Failed records are retained without replacement; unavailable trajectories are labelled. Vehicle outlines use the saved rear-axle geometry. Steering is the reference value computed as atan(wheelbase times reference curvature), not the actual steering response. The implementations are disclosed mechanism adaptations. Common evaluation does not establish native optimizer or controller completion.

Font requirement: Times New Roman installed. The package root additionally preserves all selected original MAT/CSV/JSON records for Seeds 1, 2 and 3 in Source_Records_Selected; these are not dependencies of this standalone folder.
