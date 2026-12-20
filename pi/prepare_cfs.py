"""Assemble a new cFS mission without modifying the supplied reference tree."""
import argparse
from pathlib import Path
import shutil

ROOT=Path(__file__).resolve().parent

def prepare(bundle,output):
    bundle=Path(bundle).resolve();output=Path(output).resolve()
    if output.exists():raise ValueError('Destination already exists; choose a new directory.')
    for name in ('cfe','osal','psp','apps/sch_lab','tools/elf2cfetbl'):
        if not (bundle/name/'CMakeLists.txt').is_file():raise ValueError(f'Incomplete cFS bundle: {name}')
    output.mkdir(parents=True)
    ignore=shutil.ignore_patterns('.git','build','__pycache__')
    for name in ('cfe','osal','psp','apps/sch_lab','tools/elf2cfetbl'):
        shutil.copytree(bundle/name,output/name,ignore=ignore)
    (output/'tools/CMakeLists.txt').write_text('project(APOLLO_TOOLS C)\nadd_subdirectory(elf2cfetbl)\n')
    defaults=bundle/'cfe/cmake/sample_defs'
    if not defaults.is_dir():defaults=bundle/'sample_defs'
    shutil.copytree(defaults,output/'apollo_defs',ignore=ignore)
    for name,source in [('agc','agc_app.c'),('ags','ags_app.c'),('lvdc','lvdc_app.c'),('apollo_io','apollo_io.c')]:
        dest=output/'apps'/name;dest.mkdir(parents=True)
        for file in [ROOT/'cfs'/source,ROOT/'cfs/apollo_bus.h',ROOT/'core/apollo.c',ROOT/'core/apollo.h',ROOT/'core/mission_state.h',ROOT/'core/mission_dynamics.h']:
            shutil.copy2(file,dest/file.name)
        cmake=f'project(APOLLO_{name.upper()} C)\nadd_cfe_app({name} {source} apollo.c)\ntarget_include_directories({name} PUBLIC ${{CMAKE_CURRENT_SOURCE_DIR}})\ntarget_link_libraries({name} m)\n'
        if name=='agc':
            shutil.copy2(ROOT/'cfs/landmark_tbl.c',dest/'landmark_tbl.c')
            cmake+='add_cfe_tables(agc landmark_tbl.c)\n'
        (dest/'CMakeLists.txt').write_text(cmake)
    shutil.copy2(ROOT/'cfs/sch_lab_table.c',output/'apps/sch_lab/fsw/tables/sch_lab_table.c')
    shutil.copy2(ROOT/'cfs/cfe_es_startup.scr',output/'apollo_defs/cpu1_cfe_es_startup.scr')
    (output/'apollo_defs/targets.cmake').write_text('''set(MISSION_NAME "ApolloFlightLab")
set(SPACECRAFT_ID 0x42)
set(MISSION_CPUNAMES cpu1)
set(cpu1_PROCESSORID 1)
set(cpu1_APPLIST agc ags lvdc apollo_io sch_lab)
set(cpu1_FILELIST cfe_es_startup.scr)
set(cpu1_SYSTEM i686-linux-gnu)
''')
    # Older add_cfe_tables does not inherit per-target include directories.
    (output/'apps/agc/CMakeLists.txt').write_text((output/'apps/agc/CMakeLists.txt').read_text()+'include_directories(${CMAKE_CURRENT_SOURCE_DIR})\n')
    print('Assembled',output)
    print('On Linux, from that directory:')
    print('cmake -S cfe -B build -DMISSIONCONFIG=apollo -DSIMULATION=native -DCMAKE_INSTALL_PREFIX=$PWD/install')
    print('cmake --build build --target mission-all --parallel 4')
    print('cmake --build build --target mission-install')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('bundle');p.add_argument('output');a=p.parse_args()
    prepare(a.bundle,a.output)
