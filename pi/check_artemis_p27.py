from agc_p27 import matrix_bench,state_vector_bench
import json
from pathlib import Path
if __name__=='__main__':
    r={'matrix':matrix_bench('Artemis072'),'vectors':state_vector_bench('Artemis072')}
    Path('validation/artemis-p27.json').write_text(json.dumps(r,indent=2)+'\n')
    print('Artemis',r['matrix']['passed'],r['vectors']['passed'])
