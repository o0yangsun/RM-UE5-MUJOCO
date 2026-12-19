"""Create the shared unlit signal material in Unreal Editor."""
import unreal as u

name="M_CoreLamp"
folder="/Game/RMTraining"
path=f"{folder}/{name}"
if not u.EditorAssetLibrary.does_asset_exist(path):
    material=u.AssetToolsHelpers.get_asset_tools().create_asset(name,folder,u.Material,u.MaterialFactoryNew())
    material.set_editor_property("two_sided",True)
    material.set_editor_property("shading_model",u.MaterialShadingModel.MSM_UNLIT)
    expression=u.MaterialEditingLibrary.create_material_expression(material,u.MaterialExpressionVectorParameter,-300,0)
    expression.set_editor_property("parameter_name","LampColor")
    expression.set_editor_property("default_value",u.LinearColor(1,1,1,1))
    u.MaterialEditingLibrary.connect_material_property(expression,"",u.MaterialProperty.MP_EMISSIVE_COLOR)
    u.MaterialEditingLibrary.recompile_material(material)
    if not u.EditorAssetLibrary.save_loaded_asset(material,only_if_is_dirty=False):
        raise RuntimeError("Could not save core lamp material")
u.log("RM_CORE_LAMP_READY")
