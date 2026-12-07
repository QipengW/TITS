from pathlib import Path
import json,shutil
root=Path(__file__).resolve().parent
for item in json.loads((root/'audit/figure_manifest.json').read_text(encoding='utf-8')):
 folder=root/item['Folder'];shutil.copy2(root/'templates/FP_render.m',folder/'helpers/FP_render.m')
 source=folder/(item['Figure']+'_data.csv');shutil.copy2(source,folder/'data/plot_data.csv')
print('Standalone helper code and immutable CSV inputs synchronized')
