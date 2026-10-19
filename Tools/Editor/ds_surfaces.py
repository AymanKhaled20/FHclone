"""Which road surface each proving-ground material is, and the physical-material assets that carry it.

PG_SURFACES maps a proving-ground surface key (Tools/Editor/scripts/proving_ground.py SURFACES) to
(surface id in Data/Surfaces/surfaces.json, wetness 0-1, standing water depth m). Phase 14 adds the City Sample
materials here. Importable without the editor (the tests check the ids); unreal is imported only when needed.
"""

PHYS_CLASS = "/Script/DriveSimPhysics.DSPhysicalMaterial"

PG_SURFACES = {
    "asphalt":         ("asphalt", 0.0, 0.0),
    "asphalt_wet":     ("asphalt", 1.0, 0.0005),  # wet, the water inside the texture: no film
    "asphalt_flooded": ("asphalt", 1.0, 0.010),   # 10 mm of standing water: the aquaplaning strip
    "concrete":        ("concrete", 0.0, 0.0),
    "gravel":          ("gravel", 0.0, 0.0),
    "grass":           ("grass", 0.0, 0.0),
    "dirt":            ("dirt", 0.0, 0.0),
    "kerb":            ("kerb", 0.0, 0.0),
    "kerb_white":      ("kerb", 0.0, 0.0),
    "marking":         ("painted_line", 0.0, 0.0),
    "marking_yel":     ("painted_line", 0.0, 0.0),
    "cone":            ("concrete", 0.0, 0.0),        # not driven on; a wheel on one is on something hard
    "rail":            ("concrete", 0.0, 0.0),
}


def make_physical_material(path, key, friction):
    """Creates or updates the UDSPhysicalMaterial at `path` for proving-ground surface `key`. A plain
    PhysicalMaterial left there by an older build is replaced (references to it are cleared by the delete)."""
    import unreal

    surface_id, wetness, water_depth = PG_SURFACES[key]
    lib = unreal.EditorAssetLibrary
    cls = unreal.load_class(None, PHYS_CLASS)
    phys = unreal.load_asset(path) if lib.does_asset_exist(path) else None
    if phys is not None and not isinstance(phys, unreal.DSPhysicalMaterial):
        lib.delete_asset(path)
        del phys
        unreal.SystemLibrary.collect_garbage()  # a force-deleted object can linger until collected
        phys = None
    if phys is None:
        folder, name = path.rsplit("/", 1)
        factory = unreal.PhysicalMaterialFactoryNew()
        factory.set_editor_property("physical_material_class", cls)
        phys = unreal.AssetToolsHelpers.get_asset_tools().create_asset(name, folder, cls, factory)
        if phys is None:
            raise RuntimeError(f"could not create {path} as a DSPhysicalMaterial (an old asset is still loaded?)")
    # UE friction only matters for the chassis body touching the scenery; the tyres use the surface table.
    phys.set_editor_property("friction", friction)
    phys.set_editor_property("static_friction", friction)
    phys.set_editor_property("surface_id", surface_id)
    phys.set_editor_property("wetness", wetness)
    phys.set_editor_property("water_depth", water_depth)
    lib.save_loaded_asset(phys)
    return phys
