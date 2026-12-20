import * as THREE from "three";
import { HDRLoader } from "three/addons/loaders/HDRLoader.js";

// Both players use the HDR light probe and linear-to-sRGB base color maps
// baked from the Cycles materials by tools/bake_cycles_studio.py.
export function createStudio(scene, renderer, sun, rim, canvasFallback, root="./", redraw=()=>{}) {
  const folder = root+"cycles/studio/";
  const loader = new THREE.TextureLoader();
  const gl = renderer.getContext?.();
  const debug = gl?.getExtension("WEBGL_debug_renderer_info");
  const software = debug && /swiftshader|llvmpipe/i.test(gl.getParameter(debug.UNMASKED_RENDERER_WEBGL));
  const texture = (file, repeat) => {
    const map = loader.load(folder+file,redraw);
    map.colorSpace = THREE.SRGBColorSpace;
    map.wrapS = map.wrapT = THREE.MirroredRepeatWrapping;
    map.repeat.set(repeat,repeat);
    map.anisotropy = 4;
    map.userData.sharedStudio = true;
    return map;
  };
  const wood = texture("oak.png",1);
  const stained = texture("stained.png",1);
  const plate = texture("plate.png",50);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(50,50),
    new THREE.MeshStandardMaterial({map:plate,roughness:.47,metalness:.55}));
  floor.position.z=-.001;
  floor.receiveShadow=true;
  scene.add(floor);
  let environment;
  let studio = true;
  if (!canvasFallback) {
    renderer.shadowMap.enabled = !software;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    sun.castShadow = !software;
    sun.shadow.mapSize.set(1536,1536);
    Object.assign(sun.shadow.camera,{left:-3,right:3,top:3,bottom:-3,near:.1,far:20});
    sun.shadow.bias=-.0001;
    sun.shadow.normalBias=.002;
    new HDRLoader().load(folder+"studio.hdr",probe=>{
      probe.mapping = THREE.EquirectangularReflectionMapping;
      environment = probe;
      scene.environmentRotation.x = Math.PI/2;
      if (studio) scene.environment = environment;
      redraw();
    });
  }
  function furniture(dark=false) {
    return new THREE.MeshPhysicalMaterial({map:dark?stained:wood,roughness:dark?.37:.4,
      clearcoat:.13,clearcoatRoughness:.24});
  }
  function fixture() {
    return new THREE.MeshStandardMaterial({color:new THREE.Color(.091,.139,.171),roughness:.34,metalness:.59});
  }
  return {
    mode:"studio", furniture, fixture,
    set(mode,grid) {
      this.mode=mode;
      studio=mode==="studio";
      floor.visible=studio;
      if(grid) grid.visible=!studio;
      scene.background = new THREE.Color(studio ? 0xaebac3 : 0x0c1423);
      scene.fog = studio ? new THREE.Fog(0x526576,4,12) : new THREE.FogExp2(0x0c1423,.06);
      scene.environment = studio ? environment : null;
      scene.environmentIntensity = .63;
      renderer.toneMapping = studio ? THREE.AgXToneMapping : THREE.ACESFilmicToneMapping;
      renderer.toneMappingExposure = studio ? 1.15 : 1.25;
      sun.position.set(...(studio?[-1.5,-1.6,3.5]:[3,-2,5]));
      rim.position.set(...(studio?[2.1,.8,2.8]:[-2,3,2]));
      sun.color.set(studio?0xffeee0:0xddeaff);
      rim.color.set(studio?0xdcecff:0x4ac7ba);
      sun.intensity=studio?1.85:3.5;
      rim.intensity=studio?.81:1.8;
      scene.children.filter(x=>x.isAmbientLight).forEach(x=>x.intensity=studio?.48:1.7);
    },
    materialize(robot,role,mode) {
      robot.traverse(node=>{
        if(!node.isMesh)return;
        node.castShadow=node.receiveShadow=true;
        if(mode==="collision")return;
        let link=node;
        while(link && !link.isURDFLink)link=link.parent;
        const materials=Array.isArray(node.material)?node.material:[node.material];
        const updated=materials.map(old=>{
          if(!old||old.userData.studio)return old;
          const name=(old.name||"").toLowerCase();
          const isWood = name.includes("wood") || ["free_furniture","free_articulated_object","articulated_object"].includes(role);
          const light = (old.color?.r||0)+(old.color?.g||0)+(old.color?.b||0);
          let m;
          if (role==="static_jig")m=fixture();
          else if (name.includes("metal"))m=new THREE.MeshStandardMaterial({color:new THREE.Color(.36,.40,.45),roughness:.29,metalness:.84});
          else if(isWood)m=furniture(role==="free_articulated_object" && link?.name==="base");
          else if(name==="tool")m=new THREE.MeshStandardMaterial({color:new THREE.Color(.014,.173,.187),roughness:.43});
          else m=new THREE.MeshStandardMaterial({color:old.color?.clone()||new THREE.Color(.78,.804,.819),
            map:old.map||null,roughness:light<.2?.38:.27,metalness:light<.2?.46:.09,
            transparent:old.transparent,opacity:old.opacity,side:old.side});
          m.name=old.name;
          m.userData.studio=true;
          return m;
        });
        node.material=updated.length===1?updated[0]:updated;
      });
    }
  };
}
