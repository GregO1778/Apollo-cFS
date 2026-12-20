"""Post-staging component balance. Engineering perturbations, not calibration."""
import itertools
import math

def assemble(parts, geometry):
    if any(not math.isfinite(m) or m <= 0 for m in parts.values()):
        raise ValueError("Nonphysical retained mass")
    mass=math.fsum(parts.values())
    axes=range(3)
    x={k:geometry[k]["center_body_m"] for k in parts}
    center=[math.fsum(m*x[k][a] for k,m in parts.items())/mass for a in axes]
    def entry(a,b):
        terms=[m*geometry[k]["inertia_per_kg_m2"][a][b] for k,m in parts.items()]
        for k,l in itertools.combinations(parts,2):
            v=[q-r for q,r in zip(x[k],x[l])]
            terms.append(parts[k]*parts[l]/mass*(math.fsum(z*z for z in v) * (a==b)-v[a]*v[b]))
        return math.fsum(terms)
    return mass,center,[[entry(a,b) for b in axes] for a in axes]

def audit(cfg,row):
    p=row["prop"]
    s=p["stages"]["SIVB"]
    c=cfg["propulsion"]
    if not s["attached"] or any(p["stages"][k]["attached"] for k in ("SIC","SII")):
        raise ValueError("Requires retained S-IVB only")
    parts=dict(payload=c["payload_kg"]-row["tower"]-row["cooling"]["vented_kg"],
               SIVB_dry=c["stages"]["SIVB"]["dry_kg"]-p["services"]["SIVB"]["vented_kg"],
               SIVB_fuel=s["fuel"],SIVB_oxidizer=s["oxidizer"])
    upper=c["stages"]["SIVB"]
    if "tank_vents" in upper:
        tank=p["tank_vents"]["SIVB"]
        added=tank["engine_return_kg"] if "engine_return" in upper["tank_vents"] else 0.
        if not all(math.isfinite(v) and v>=0 for v in (added,tank["vented_kg"])):
            raise ValueError("Invalid tank transfer ledger")
        parts["SIVB_dry"]+=added-tank["vented_kg"]
    start=c.get("start_preparation",{})
    if "physical_tank" in start:
        charge=p["start_preparation"]["physical_tank"]
        delta=charge["gas_kg"]-start["physical_tank"]["capacity_kg"]*start["initial_charge"]
        if not math.isclose(delta,charge["retained_gas_delta_kg"],abs_tol=1e-9):
            raise ValueError("Start tank inventory mismatch")
        parts["SIVB_dry"]+=delta
    for n,e in enumerate(p["ullage"]["engines"],1):
        parts["SIVB_APS"+str(n)]=e["propellant"]
    mass,center,inertia=assemble(parts,cfg["geometry"])
    observed=row["m"]
    impulse=math.fsum([v for q in p["stages"].values() for v in q["engine_impulse"]]+[p["ullage"]["impulse_ns"],p["continuous_vent"]["impulse_ns"]])
    errors=dict(mass_kg=max(abs(mass-q) for q in (p["mass_kg"],observed["mass"])),
        closure_kg=abs(mass+p["consumed_mass_kg"]+p["released_mass_kg"]-2961858),
        center_m=math.dist(center,observed["center"]),
        tensor_kg_m2=max(abs(v-w) for a,b in zip(inertia,observed["inertia"]) for v,w in zip(a,b)),
        propulsion_impulse_ns=abs(impulse-p["impulse_ns"]))
    for key,tol in dict(mass_kg=.0001,closure_kg=.0001,center_m=1e-7,tensor_kg_m2=.1,propulsion_impulse_ns=.01).items():
        if not math.isfinite(errors[key]) or errors[key]>tol:
            raise ValueError((key,errors))
    # Independent +/-1% component masses, fixed geometry. Coordinate
    # extrema occur at vertices (linear fractional). Diagonal
    # moments about fixed coordinate directions increase monotonically
    # with each mass as minima of positive weighted squared distances.
    cases=[assemble(dict(zip(parts,values)),cfg["geometry"]) for values in
           itertools.product(*[(.99*m,1.01*m) for m in parts.values()])]
    return dict(seconds=row["t"],errors=errors,mass_kg=mass,vertices=len(cases),
        max_center_displacement_m=max(math.dist(x,center) for _,x,_ in cases),
        diagonal_ranges_kg_m2=[[min(v[j][j] for _,_,v in cases),max(v[j][j] for _,_,v in cases)] for j in range(3)],
        flight_calibrated=False)
