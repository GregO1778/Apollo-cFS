"""Generate an auditable compatibility source; never edit archived yaAGC."""
from pathlib import Path
import hashlib
import json

def generate(original):
    original=Path(original)
    vendor=original/"vendor"
    source=vendor/"yaAGC/agc_engine.c"
    data=source.read_bytes()
    expected=json.loads((vendor/"UPSTREAM.json").read_text())["sha256"]["yaAGC/agc_engine.c"]
    if hashlib.sha256(data).hexdigest()!=expected:
        raise ValueError("Refusing AGC compatibility patch: upstream source hash differs")
    text=data.decode("utf-8")
    start=text.index("  // Finally, stuff for driving the optics shaft & trunnion CDUs.")
    end=text.index("  // Okay, here's the stuff that actually has to do with decoding instructions.",start)
    block=text[start:end]
    if block.count("[RegOPTX]")!=3 or block.count("[RegOPTY]")!=3:
        raise ValueError("Unexpected optical/radar CDU output block")
    patched=block.replace("[RegOPTX]","[RegOPTXCMD]").replace("[RegOPTY]","[RegOPTYCMD]")
    text=text[:start]+patched+text[end:]
    start=text.index('#ifdef GYRO_TIMING_SIMULATED')
    end=text.index('#endif // GYRO_TIMING_SIMULATED',start)+len('#endif // GYRO_TIMING_SIMULATED')
    # The instruction engine returns early on counter-service cycles. A timer
    # here therefore loses pulses. The host services the peripheral after every
    # MCT, including those early returns, without modifying the archived source.
    text=text[:start]+"/* Fine gyro counter is serviced each MCT by agc_host.c. */\n"+text[end:]
    # Reuse the exact pinned upstream GOJAM body for an explicit adapter reset.
    # No parity-fault injection, image reload, or edits to the archived vendor.
    begin=text.index("              int i;",text.index("// If we triggered any alarms, simulate a GOJAM"))
    end=text.index("\n            }",begin)
    body=text[begin:end]
    if body.count("CpuWriteIO(")!=9 or "State->ExtraDelay += 2;" not in body:
        raise ValueError("Unexpected upstream GOJAM body")
    text=text[:begin]+"              ApolloRetainedGojam(State);"+text[end:]
    declaration="int\nagc_engine (agc_t * State)"
    if text.count(declaration)!=1:raise ValueError("Unexpected AGC entry point")
    text=text.replace(declaration,"void ApolloRetainedGojam(agc_t * State)\n{\n"+body+"\n}\n\n"+declaration)
    target=original/"agc_engine_compat.c"
    target.write_text(text,encoding="utf-8",newline="\n")
    metadata=dict(upstream_sha256=expected,generated_sha256=hashlib.sha256(target.read_bytes()).hexdigest(),
                  correction="Use command registers 054/053 for shaft/trunnion output 0172/0171; preserve angle input registers 036/035",
                  changes=8,upstream_modified=False,
                  retained_restart="Exact upstream GOJAM body shared by alarms and explicit adapter reset; power-rail transients not modeled",
                  fine_gyro_output='Individual 3200 Hz pulses, rounded up to the next MCT; no burst front-loading',
                  fine_gyro_clock='floor(3*CycleCounter/80); reset follows CPU cycle epoch',
                  hardware_pulse_timing_modeled=False,
                  timing_limits='MCT-resolution output; analog servo and counter-bus arbitration not modeled')
    (original/"agc-engine-compatibility.json").write_text(json.dumps(metadata,indent=2)+"\n")
    return target
