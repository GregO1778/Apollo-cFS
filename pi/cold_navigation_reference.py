"""Express physical reference vectors in the original, optically recovered frame.

This is a coordinate conversion, not a correction to computer or vehicle state.
The caller must first qualify original P51 and its physical optical observations.
"""
from agc_state_units import decode_arithmetic

def transform(alignment,state):
 b=alignment['expected_reference'];w=alignment['reference_words']
 a=[[decode_arithmetic(w[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
 # Invert the decoded pre-outage matrix; its stored numbers are quantized.
 cof=[[b[(i+1)%3][(j+1)%3]*b[(i+2)%3][(j+2)%3]-b[(i+1)%3][(j+2)%3]*b[(i+2)%3][(j+1)%3] for j in range(3)] for i in range(3)]
 det=sum(b[0][j]*cof[0][j] for j in range(3))
 if abs(det)<.99:raise ValueError('Invalid physical reference matrix')
 t=[[sum(a[i][k]*cof[j][k]/det for k in range(3)) for j in range(3)] for i in range(3)]
 return [sum(t[i][j]*state[k+j] for j in range(3)) for k in (0,3) for i in range(3)]
