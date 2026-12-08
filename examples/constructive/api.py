"""Example-only materials/cameras; immutable geometry records come from CYBR."""
from dataclasses import dataclass,field
from pathlib import Path
from cybrgeo.presentation import Part,Bundle,translation,rotation
ROOT=Path(__file__).resolve().parents[2]

@dataclass
class Example:
    title: str
    graph: object
    outputs: tuple[str, ...]
    cameras: dict
    edits: list = field(default_factory=list)
    limits: dict = field(default_factory=dict)
    materials: dict = field(default_factory=dict)

    def parts(self):
        return tuple(p for key in self.outputs for p in self.graph[key].parts)

MATERIALS = {
 'headphone_shell': {'color':[.52,.49,.43], 'roughness':.32, 'metallic':.15, 'coat':.12},
 'acoustic_fabric': {'color':[.025,.029,.034], 'roughness':.85, 'metallic':0., 'sheen':.25, 'microtexture':{'period_um':170,'height_um':4.0,'roughness_variation':.055}},
 'fabric_teal': {'color':[.014,.12,.135], 'roughness':.66, 'metallic':0., 'sheen':.08, 'microtexture':{'period_um':230,'height_um':6.0,'roughness_variation':.045}},
 'fabric_dark': {'color':[.012,.026,.045], 'roughness':.69, 'metallic':0., 'sheen':.06, 'microtexture':{'period_um':230,'height_um':6.0,'roughness_variation':.045}},
 'pen_lacquer': {'color':[.007,.055,.044], 'roughness':.17, 'metallic':0., 'coat':.55, 'coat_roughness':.13, 'microtexture':{'period_um':30,'height_um':.06,'roughness_variation':.012}},
 'gold': {'color':[.83,.58,.22], 'roughness':.18, 'metallic':1., 'anisotropy':.18, 'microtexture':{'period_um':18,'height_um':.04,'roughness_variation':.018}},
 'ebonite': {'color':[.018,.012,.008], 'roughness':.32, 'metallic':0.},
 'iridium': {'color':[.72,.75,.79], 'roughness':.16, 'metallic':1.},
 'brake_red': {'color':[.28,.012,.016], 'roughness':.29, 'metallic':.82, 'coat':.12, 'microtexture':{'period_um':38,'height_um':.22,'roughness_variation':.035}},
 'anodized_red': {'color':[.28,.012,.016], 'roughness':.29, 'metallic':.82, 'coat':.12, 'microtexture':{'period_um':38,'height_um':.22,'roughness_variation':.035}},
 'titanium': {'color':[.29,.32,.35], 'roughness':.27, 'metallic':1.},
 'friction': {'color':[.035,.030,.024], 'roughness':.83, 'metallic':.15},
 'friction_pad': {'color':[.035,.030,.024], 'roughness':.83, 'metallic':.15, 'microtexture':{'period_um':140,'height_um':2.5,'roughness_variation':.08}},
 'hydraulic_amber': {'color':[.21,.079,.009], 'roughness':.15, 'metallic':0., 'transmission':.65, 'ior':1.46},
 'seal_green': {'color':[.025,.12,.065], 'roughness':.5, 'metallic':0.},
 'walnut': {'color':[.16,.073,.027], 'roughness':.43, 'metallic':0., 'coat':.035, 'coat_roughness':.4, 'finish':'wood', 'grain_scale':[10.,10.,.7], 'grain_dark':[.065,.019,.006]},
 'oak': {'color':[.42,.25,.105], 'roughness':.4, 'metallic':0., 'coat':.08, 'finish':'wood', 'grain_scale':[7.,7.,.5], 'grain_dark':[.21,.085,.026]},
 'satin_black': {'color':[.019,.022,.025], 'roughness':.29, 'metallic':.72, 'coat':.08},
 'graphite': {'color':[.036,.043,.052], 'roughness':.36, 'metallic':.65},
 'aluminum': {'color':[.53,.58,.63], 'roughness':.24, 'metallic':1., 'anisotropy':.35},
 'steel': {'color':[.31,.36,.42], 'roughness':.21, 'metallic':1., 'anisotropy':.25},
 'brushed_stainless': {'color':[.62,.66,.70], 'roughness':.27, 'metallic':1., 'anisotropy':.65, 'microtexture':{'period_um':24,'height_um':.12,'roughness_variation':.025}},
 'bronze': {'color':[.43,.27,.135], 'roughness':.25, 'metallic':1., 'anisotropy':.28},
 'iris_blade': {'color':[.39,.44,.50], 'roughness':.28, 'metallic':1., 'anisotropy':.55},
 'iris_blue': {'color':[.018,.075,.12], 'roughness':.25, 'metallic':.8, 'coat':.1},
 'brass': {'color':[.59,.35,.12], 'roughness':.25, 'metallic':1., 'anisotropy':.2},
 'rubber': {'color':[.008,.010,.013], 'roughness':.55, 'metallic':0.},
 'ceramic': {'color':[.52,.55,.53], 'roughness':.32, 'metallic':.02, 'coat':.08},
 'glass': {'color':[.94,.985,.97], 'roughness':.018, 'metallic':0., 'transmission':1., 'ior':1.5},
 'concrete': {'color':[.34,.32,.29], 'roughness':.73, 'metallic':0.},
 'leather': {'color':[.025,.017,.012], 'roughness':.47, 'metallic':0.},
 'copper': {'color':[.67,.25,.10], 'roughness':.26, 'metallic':1.},
}
