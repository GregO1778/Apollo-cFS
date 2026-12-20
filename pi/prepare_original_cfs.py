"""Prepare a separate Linux cFS mission for original engines; GPL-2.0-or-later."""
import argparse
import json
from pathlib import Path
import shutil
from prepare_cfs import prepare,ROOT
from original.agc_compat import generate as generate_agc_compat

CONFIGS=[('orig_lm','LM','agc','Luminary210/Luminary210.bin',1024000,12),
         ('orig_cm','CM','agc','Artemis072/Artemis072.bin',1024000,12),
         ('orig_ags','AGS','ags','FP8/FP8.bin',1024000,1),
         ('orig_lvdc','LVDC','lvdc','AS512/AS512-runtime.tsv',2048000,168)]
SOURCES={'agc':['yaAGC/agc_engine.c','yaAGC/agc_engine_init.c'],
         'ags':['yaAGS/aea_engine.c','yaAGS/aea_engine_init.c'],
         'lvdc':['yaLVDC/runOneInstruction.c','yaLVDC/readAssemblies.c','yaLVDC/processInterruptsAndIO.c']}


def copy_navigation_support(output):
    # The acceptance runner compares native engines with cFS. Ship source inputs
    # for building its native libraries; never copy a host-specific DLL/SO.
    output=Path(output);original=output/'original'
    # The closure runner requires the complete software test baseline, including
    # C fixtures and immutable sample records, not a silently reduced subset.
    for source in ROOT.glob('*.py'):shutil.copy2(source,output/source.name)
    for folder in ('tests','core','cfs','web','config','procedures','references','scenarios'):
        # Empty optional configuration directories may be absent from archives.
        if folder=='config' and not (ROOT/folder).exists():
            (output/folder).mkdir(exist_ok=True)
        else:
            shutil.copytree(ROOT/folder,output/folder,dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__'))
    original.mkdir(exist_ok=True)
    for source in (ROOT/'original').iterdir():
        if source.is_file() and source.name not in ('agc_engine_compat.c','agc-engine-compatibility.json'):shutil.copy2(source,original/source.name)
    shutil.copytree(ROOT/'original/programs',original/'programs',dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__'))
    (output/'validation').mkdir(exist_ok=True)
    for relative in ('native-v47-navigation.json',
                     'c1-powered-ascent-native-cfs-clock.json',
                     'c1-powered-ascent-cfs-20ms-v2/powered-flight.json',
                     'c1-powered-descent-native-cfs-clock.json',
                     'c1-powered-descent-cfs-20ms/powered-flight.json',
                     'cm-terminal-braking-v11.json'):
        destination=output/'validation'/relative
        destination.parent.mkdir(parents=True,exist_ok=True)
        if (ROOT/'validation'/relative).is_file():
            shutil.copy2(ROOT/'validation'/relative,destination)

    for name in ('agc_p27.py','agc_clock_initialization.py','apollo17_navigation_parameters.py',
                 'navigation_cfs_acceptance.py','run_navigation_cfs_acceptance.py',
                 'original_runtime.py','original_fleet.py','cfs_console_service.py','build_electrical.py',
                 'NAVIGATION-CFS-COMPLETION.md','v47_navigation.py','v47_cfs_acceptance.py',
                 'navigation_receiver_cases.py','v47_orbit_reference.py','run_v47_cfs_acceptance.py',
                 'run_navigation_timing_acceptance.py','CATEGORY-A-STATUS.md',
                 'run_asa_gyro_cfs_acceptance.py','ASA-GYRO-INTERFACE.md',
                 'run_ab_interfaces_cfs_acceptance.py','run_category_ab_acceptance.py','CATEGORY-AB-SOFTWARE.md','NAVIGATION-DELIVERY-FAULTS.md',
                 'run_receiver_cfs_acceptance.py','validate_navigation_receiver.py',
                 'PGNS-AGS-TRANSFER.md','run_recovery_cfs_acceptance.py','CFS-RECOVERY.md',
                 'dsky_controls.py','run_dsky_cfs_acceptance.py','DSKY-CFS-CONTROLS.md',
                 'deda_controls.py','run_deda_cfs_acceptance.py','DEDA-CFS-CONTROLS.md',
                 'sustained_run.py','run_operations_cfs_acceptance.py','CFS-OPERATIONS-20260927.md',
                 'fleet_checkpoint.py','run_checkpoint_cfs_acceptance.py','run_category_e_acceptance.py','CFS-CATEGORY-E.md','LANDING-RADAR-BEAM-TRACKING.md','CATEGORY-D-CLOSURE-REVIEW.md','CATEGORY-D-RADAR-MECHANICS.md','RADAR-CDU-COMPATIBILITY.md','LANDING-ALTIMETER-FM.md','RADAR-ANTENNA-CONTROL.md'):
        if name.endswith('.md') and not (ROOT/name).is_file():continue
        shutil.copy2(ROOT/name,output/name)
    (output/'tests').mkdir(exist_ok=True)
    for name in ('test_asa_gyro.py','test_cfs_live.py','test_cfs_recovery.py','test_dsky_controls.py','test_deda_controls.py','test_electrical_build.py','test_sustained_run.py','test_fleet_checkpoint.py','test_console_health.py'):
        shutil.copy2(ROOT/'tests'/name,output/'tests'/name)
    for name in ('telemetry.py','lvdc_host.c','ags_host.c','agc_host.c'):
        shutil.copy2(ROOT/'original'/name,original/name)
    (output/'procedures').mkdir(exist_ok=True)
    for name in ('lm-p06-standby-wake.json','cm-p06-standby-wake.json'):
        shutil.copy2(ROOT/'procedures'/name,output/'procedures'/name)
    target=original/'programs/Luminary210';target.mkdir(parents=True,exist_ok=True)
    shutil.copy2(ROOT/'original/programs/Luminary210/CONTROLLED_CONSTANTS.agc',target/'CONTROLLED_CONSTANTS.agc')
    target=original/'programs/AS512';target.mkdir(parents=True,exist_ok=True)
    shutil.copy2(ROOT/'original/programs/AS512/AS512-runtime.tsv',target/'AS512-runtime.tsv')
    target=original/'programs/FP8';target.mkdir(parents=True,exist_ok=True)
    for name in ('FP8.aea','yaLEMAP.lst'):
        shutil.copy2(ROOT/'original/programs/FP8'/name,target/name)
    for program in ('Luminary210','Artemis072'):
        target=original/'programs'/program;target.mkdir(parents=True,exist_ok=True)
        for name in (program+'.bin','UPDATE_PROGRAM.agc'):
            shutil.copy2(ROOT/'original/programs'/program/name,target/name)


def prepare_original(bundle,output):
    if not (ROOT/'original/programs/AS512/AS512-runtime.tsv').is_file():
        raise FileNotFoundError('The four-engine mission requires external LVDC inputs, excluded from this repository.')
    output=Path(output).resolve()
    prepare(bundle,output)
    original=output/'original'
    shutil.copytree(ROOT/'original/vendor',original/'vendor')
    generate_agc_compat(original)
    shutil.copy2(ROOT/'original/electrical_events.h',original/'electrical_events.h')
    startup=[];image_names=[]
    for index,(app,label,kind,image,num,den) in enumerate(CONFIGS):
        destination=output/'apps'/app;destination.mkdir()
        for filename in ('original_app.c','original_bus.h'):shutil.copy2(ROOT/'cfs'/filename,destination/filename)
        shutil.copy2(ROOT/'original'/(kind+'_host.c'),destination/'engine_host.c')
        shutil.copy2(ROOT/'original/electrical_events.h',destination/'electrical_events.h')
        if kind=='lvdc':
            for header in ('lvda_selector.h','lvda_counter_test.h','lvda_resolver_mux.h'):
                shutil.copy2(ROOT/'original'/header,destination/header)
        source=ROOT/'original/programs'/image
        image_names.append(source.name)
        shutil.copy2(source,output/'apollo_defs'/('cpu1_'+source.name))
        virtual='/cf/'+(source.stem if kind=='lvdc' else source.name)
        definitions=[f'ORIGINAL_ENTRY=ORIG_{label}_Main',f'ORIGINAL_NAME="ORIG_{label}"',
                     f'ORIGINAL_IMAGE="{virtual}"',f'ORIGINAL_COMMAND={0x18D0+index}',f'ORIGINAL_TELEMETRY={0x08D0+index}',
                     f'ORIGINAL_CLOCK_NUM={num}',f'ORIGINAL_CLOCK_DEN={den}',f'ORIGINAL_AGC={int(kind=="agc")}',f'ORIGINAL_AGS={int(kind=="ags")}']
        engine_sources=' '.join('${CMAKE_CURRENT_SOURCE_DIR}/../../original/agc_engine_compat.c' if name=='yaAGC/agc_engine.c' else '${VENDOR}/'+name for name in SOURCES[kind])
        cmake=f'''project({app} C)
set(VENDOR "${{CMAKE_CURRENT_SOURCE_DIR}}/../../original/vendor")
add_cfe_app({app} original_app.c engine_host.c {engine_sources})
target_include_directories({app} PRIVATE ${{CMAKE_CURRENT_SOURCE_DIR}} ${{VENDOR}}/yaAGC ${{VENDOR}}/yaAGS ${{VENDOR}}/yaLVDC)
target_compile_options({app} PRIVATE -fcommon -fvisibility=hidden)
target_compile_definitions({app} PRIVATE unix)
# Preserve pinned legacy sources. Their warnings remain visible, but NASA's
# global -Werror stays enforced on our adapter and host wrapper.
set_source_files_properties({engine_sources} PROPERTIES COMPILE_OPTIONS "-Wno-error")
target_link_libraries({app} m)
set_property(TARGET {app} APPEND_STRING PROPERTY LINK_FLAGS " -Wl,-Bsymbolic")
'''
        # Bracket quoting preserves literal quotes in image/name compiler defines.
        cmake+=f'target_compile_definitions({app} PRIVATE '+' '.join('[=['+d+']=]' for d in definitions)+')\n'
        (destination/'CMakeLists.txt').write_text(cmake,encoding='utf-8')
        startup.append(f'CFE_APP, /cf/{app}.so, ORIG_{label}_Main, ORIG_{label}, {50+index}, 65536, 0x0, 0;')
    io=output/'apps/orig_io';io.mkdir()
    for filename in ('original_io.c','original_bus.h'):shutil.copy2(ROOT/'cfs'/filename,io/filename)
    (io/'CMakeLists.txt').write_text('project(orig_io C)\nadd_cfe_app(orig_io original_io.c)\ntarget_include_directories(orig_io PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})\n')
    startup.append('CFE_APP, /cf/orig_io.so, ORIGINAL_IO_AppMain, ORIG_IO, 80, 32768, 0x0, 0;')
    startup.append('CFE_APP, /cf/sch_lab.so, SCH_LAB_AppMain, SCH_LAB, 40, 16384, 0x0, 0;')
    (output/'apollo_defs/cpu1_cfe_es_startup.scr').write_text('\n'.join(startup)+'\n')
    table=(ROOT/'cfs/sch_lab_table.c').read_text().replace('0x18C8','0x18D8')
    (output/'apps/sch_lab/fsw/tables/sch_lab_table.c').write_text(table)
    targets=(output/'apollo_defs/targets.cmake').read_text()
    targets=targets.replace('set(cpu1_APPLIST agc ags lvdc apollo_io sch_lab)','set(cpu1_APPLIST orig_lm orig_cm orig_ags orig_lvdc orig_io sch_lab)')
    targets=targets.replace('set(cpu1_FILELIST cfe_es_startup.scr)','set(cpu1_FILELIST cfe_es_startup.scr '+' '.join(image_names)+')')
    (output/'apollo_defs/targets.cmake').write_text(targets)
    if (ROOT/'ORIGINAL-CFS.md').exists():shutil.copy2(ROOT/'ORIGINAL-CFS.md',output/'ORIGINAL-CFS.md')
    shutil.copy2(ROOT/'original_cfs_client.py',output/'original_cfs_client.py')
    shutil.copy2(ROOT/'validate_original_cfs.py',output/'validate_original_cfs.py')
    for filename in ('electrical_acceptance.py','spacecraft_controls.py','ELECTRICAL-INTERFACES.md','cfs_procedure.py','procedure_schedule.py','CFS-PROCEDURES.md','CFS-BRIDGE-RELIABILITY.md','P27-INITIALIZATION.md','agc_state_units.py','p27_inputs.py','agc_initialization_profiles.py','navigation_initialization.py','navigation_acceptance.py','cm_star_alignment.py','lm_star_alignment.py','v47_navigation.py','navigation_coordinates.py','apollo17_navigation_load.py','NAVIGATION-INITIALIZATION-STATUS.md','NAVIGATION-COORDINATES.md','DUAL-AGC-INITIALIZATION.md'):
        if filename.endswith('.md') and not (ROOT/filename).is_file():continue
        shutil.copy2(ROOT/filename,output/filename)
    if (ROOT/'NAVIGATION-RECEIVER.md').exists():shutil.copy2(ROOT/'NAVIGATION-RECEIVER.md',output/'NAVIGATION-RECEIVER.md')
    for filename in ('cdu_zero_link.py','CDU-ZERO-LINK.md'):
        if filename.endswith('.md') and not (ROOT/filename).is_file():continue
        shutil.copy2(ROOT/filename,output/filename)
    for filename in ('PROJECT-STATUS.md','RASPBERRY-PI-VALIDATION.md','TRANSPORT-DIAGNOSTICS.md','LINUX-VM225-VALIDATION.md','EXECUTABLE-MISSIONS.md','MISSION-DEMONSTRATIONS.md','descent_gimbal.py','DESCENT-GIMBAL.md','PROPULSION-SEPARATION.md','ascent_engine.py','ascent_acceptance.py','ASCENT-HANDOVER.md','RELEASED-STAGE-CONTACT.md','descent_engine.py','descent_acceptance.py','run_descent_cfs_acceptance.py','isolated_cfs.py','ipc_isolation_acceptance.py','IPC-ISOLATION.md','DESCENT-ENGINE.md','rcs_actuators.py','rcs_crew_acceptance.py','run_rcs_cfs_acceptance.py','RCS-CREW-ISOLATION.md','propulsion_acceptance.py','prepare_propulsion_diagnostic.py','PROPULSION-CONTROL.md','boundary_recording.py','INSTRUMENTS-AND-RECORDING.md','mission_execution.py','mission_execution_acceptance.py','historical_comparison.py','trajectory_comparison.py','HISTORICAL-EXECUTION.md','validate_ptc.py','ADDITIONAL-SOURCES.md'):
        if filename.endswith('.md') and not (ROOT/filename).is_file():continue
        shutil.copy2(ROOT/filename,output/filename)
    shutil.copytree(ROOT/'original/programs/PTC',original/'programs/PTC',dirs_exist_ok=True)
    for filename in ('cfs_vehicle.py','cfs_live.py','cfs_browser.py','cfs_browser_acceptance.py','CFS-BROWSER-OPERATION.md','lunar_environment.py','flight_radar.py','radar_geometry.py','reference_frames.py','staging.py','rigid_body.py','vehicle_dynamics_acceptance.py','VEHICLE-DYNAMICS.md','antenna_acquisition.py','radar_electronics.py','CALIBRATION-RADAR-ANTENNAS.md','CFS-VEHICLE.md','apollo17_calibration.py','APOLLO17-SOURCES.md'):
        if filename.endswith('.md') and not (ROOT/filename).is_file():continue
        shutil.copy2(ROOT/filename,output/filename)
    shutil.copytree(ROOT/'references',output/'references',dirs_exist_ok=True)
    (output/'web').mkdir(exist_ok=True)
    for name in ('cfs.html','cfs.css','cfs.js'):shutil.copy2(ROOT/'web'/name,output/'web'/name)
    shutil.copytree(ROOT/'scenarios',output/'scenarios',dirs_exist_ok=True)
    if (ROOT/'STAGING-ACQUISITION.md').exists():shutil.copy2(ROOT/'STAGING-ACQUISITION.md',output/'STAGING-ACQUISITION.md')
    for filename in ('navigation_link.py','run_navigation_link.py','NAVIGATION-LINK-STATUS.md'):
        if filename.endswith('.md') and not (ROOT/filename).is_file():continue
        shutil.copy2(ROOT/filename,output/filename)
    for kind,program in (('agc','Luminary210'),('ags','FP8')):
        shutil.copy2(ROOT/'original'/(kind+'_host.c'),original/(kind+'_host.c'))
        target=original/'programs'/program;target.mkdir(parents=True,exist_ok=True)
        shutil.copy2(ROOT/'original/programs'/program/(program+'.bin'),target/(program+'.bin'))
    (output/'original/mission.json').write_text(json.dumps({'profile':'original-engines','linux_runtime_validated':False,
        'apps':[{'name':a,'program':i,'command_mid':hex(0x18D0+n),'telemetry_mid':hex(0x08D0+n)} for n,(a,_,_,i,_,_) in enumerate(CONFIGS)]},indent=2))
    copy_navigation_support(output)
    print('Original-engine profile prepared. Apps start paused; see ORIGINAL-CFS.md.')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('bundle');parser.add_argument('output')
    args=parser.parse_args();prepare_original(args.bundle,args.output)

