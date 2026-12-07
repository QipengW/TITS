from pathlib import Path
import json
R=Path(__file__).resolve().parent
index=json.loads((R/'Figure_Index.json').read_text())
paths=''.join('{'+e['Folder']+'/}' for e in index)
text=r'''\documentclass[journal]{IEEEtran}
\usepackage{amsmath,amssymb,graphicx,booktabs}
\graphicspath{'''+paths+r'''}
\begin{document}
\title{DMU-EFS-Park Parameter Sensitivity: Executed Pilot Results}
\author{Experimental Results Package}
\maketitle
\section{Experimental Study}
\input{Parameter_Sensitivity_Analysis.tex}
\clearpage
\input{Parameter_Sensitivity_Settings.tex}
\clearpage
\input{Parameter_Sensitivity_Results.tex}
\clearpage
\input{Parameter_Sensitivity_Summary.tex}
\clearpage
\input{EFS_Parameter_Sensitivity.tex}
\clearpage
\input{paper/Appendix_Sensitivity_4p5m.tex}
\clearpage
\input{paper/Appendix_Sensitivity_5p5m.tex}
\clearpage
\input{paper/Appendix_Sensitivity_6p5m.tex}
\clearpage
'''
for e in index:
 text+='\\input{'+e['Folder']+'/caption.tex}\n\\clearpage\n'
text+='\\end{document}\n'
(R/'paper/Sensitivity_Preview.tex').write_text(text,encoding='utf8')
print('LATEX_PREVIEW_PREPARED',len(index))
