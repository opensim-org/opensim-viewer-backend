import copy
from pygltflib import GLTF2, Scene, Node, BufferFormat

from pygltflib import GLTF2, Buffer


def consolidate_buffers(g: GLTF2) -> bytes:
    """
    Collapse all buffers of `g` into one embedded blob (in place).
    Handles GLB chunks, data URIs and external .bin files.
    Returns the combined bytes.
    """
    chunks, starts, pos = [], [], 0
    for i, buf in enumerate(g.buffers):
        if buf.uri is None:                       # GLB binary chunk
            data = (g.binary_blob() or b"") if i == 0 else b""
        else:                                     # data: URI or external file
            data = g.get_data_from_buffer_uri(buf.uri)
        data = data[:buf.byteLength]

        pad = (-pos) % 4                          # keep every buffer 4-byte aligned
        chunks.append(b"\x00" * pad)
        pos += pad
        starts.append(pos)
        chunks.append(data)
        pos += len(data)

    for bv in g.bufferViews:
        bv.byteOffset = (bv.byteOffset or 0) + starts[bv.buffer]
        bv.buffer = 0

    blob = b"".join(chunks)
    g.buffers = [Buffer(byteLength=len(blob))] if blob else []
    g.set_binary_blob(blob)
    return blob

def merge_gltf(a: GLTF2, b: GLTF2,
               translation=(1.0, 0.0, 0.0),
               rotation=(0.0, 0.0, 0.0, 1.0),   # quaternion x, y, z, w
               scale=(1.0, 1.0, 1.0),
               wrapper_name="merged_offset") -> GLTF2:
    """
    Return a new GLTF2 containing everything in `a` plus everything in `b`,
    with b's scene roots placed under a new node carrying the offset transform.
    Neither input is mutated. Extensions/extras are not remapped.
    """
    a = copy.deepcopy(a)
    b = copy.deepcopy(b)

    # ---- 1. Normalize both to a single embedded binary blob -----------------
    blob_a = consolidate_buffers(a)
    blob_b = consolidate_buffers(b)
    pad = (-len(blob_a)) % 4
    byte_shift = len(blob_a) + pad
    merged_blob = blob_a + b"\x00" * pad + blob_b

    # ---- 2. Index offsets = current sizes of a's arrays ---------------------
    off = dict(
        bufferView=len(a.bufferViews), accessor=len(a.accessors),
        material=len(a.materials),     mesh=len(a.meshes),
        node=len(a.nodes),             skin=len(a.skins),
        camera=len(a.cameras),         texture=len(a.textures),
        image=len(a.images),           sampler=len(a.samplers),
    )

    def sh(v, key):
        return None if v is None else v + off[key]

    # ---- 3. Remap b's arrays ------------------------------------------------
    for bv in b.bufferViews:
        bv.buffer = 0
        bv.byteOffset = (bv.byteOffset or 0) + byte_shift

    for acc in b.accessors:
        acc.bufferView = sh(acc.bufferView, "bufferView")
        if acc.sparse:
            acc.sparse.indices.bufferView = sh(acc.sparse.indices.bufferView, "bufferView")
            acc.sparse.values.bufferView = sh(acc.sparse.values.bufferView, "bufferView")

    for img in b.images:
        img.bufferView = sh(img.bufferView, "bufferView")

    for tex in b.textures:
        tex.source = sh(tex.source, "image")
        tex.sampler = sh(tex.sampler, "sampler")

    for mat in b.materials:
        pbr = mat.pbrMetallicRoughness
        slots = [mat.normalTexture, mat.occlusionTexture, mat.emissiveTexture]
        if pbr:
            slots += [pbr.baseColorTexture, pbr.metallicRoughnessTexture]
        for info in slots:
            if info is not None:
                info.index = sh(info.index, "texture")

    for mesh in b.meshes:
        for prim in mesh.primitives:
            attrs = vars(prim.attributes)
            for k, v in attrs.items():
                if v is not None:
                    attrs[k] = v + off["accessor"]
            prim.indices = sh(prim.indices, "accessor")
            prim.material = sh(prim.material, "material")
            for target in (prim.targets or []):          # morph targets
                t = target if isinstance(target, dict) else vars(target)
                for k, v in t.items():
                    if v is not None:
                        t[k] = v + off["accessor"]

    for skin in b.skins:
        skin.inverseBindMatrices = sh(skin.inverseBindMatrices, "accessor")
        skin.skeleton = sh(skin.skeleton, "node")
        skin.joints = [j + off["node"] for j in skin.joints]

    for node in b.nodes:
        node.mesh = sh(node.mesh, "mesh")
        node.skin = sh(node.skin, "skin")
        node.camera = sh(node.camera, "camera")
        node.children = [c + off["node"] for c in (node.children or [])]

    for anim in b.animations:
        for s in anim.samplers:
            s.input += off["accessor"]
            s.output += off["accessor"]
        for ch in anim.channels:
            if ch.target.node is not None:
                ch.target.node += off["node"]

    # ---- 4. Find b's root nodes (before they're appended) -------------------
    if b.scenes:
        b_roots = sorted({n for s in b.scenes for n in (s.nodes or [])})
    else:
        child_set = {c for n in b.nodes for c in (n.children or [])}
        b_roots = [i for i in range(len(b.nodes)) if i not in child_set]
    b_roots = [r + off["node"] for r in b_roots]

    # ---- 5. Append b's arrays to a -----------------------------------------
    a.bufferViews += b.bufferViews
    a.accessors   += b.accessors
    a.materials   += b.materials
    a.meshes      += b.meshes
    a.skins       += b.skins
    a.cameras     += b.cameras
    a.textures    += b.textures
    a.images      += b.images
    a.samplers    += b.samplers
    a.nodes       += b.nodes
    a.animations  += b.animations

    # ---- 6. Wrapper node with the offset transform --------------------------
    wrapper = Node(
        name=wrapper_name,
        children=b_roots,
        translation=list(translation),
        rotation=list(rotation),
        scale=list(scale),
    )
    a.nodes.append(wrapper)
    wrapper_idx = len(a.nodes) - 1

    if not a.scenes:
        a.scenes = [Scene(nodes=[])]
    scene_idx = a.scene if a.scene is not None else 0
    a.scene = scene_idx
    a.scenes[scene_idx].nodes.append(wrapper_idx)

    # ---- 7. Write merged buffer --------------------------------------------
    a.buffers = [Buffer(byteLength=len(merged_blob))]
    a.set_binary_blob(merged_blob)
    return a