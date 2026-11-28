#ifndef DODEEDUM_FXGLTF_BRIDGE_H
#define DODEEDUM_FXGLTF_BRIDGE_H
#include "../include/dodeedum_mesh.h"
#include <optional>

namespace fx { namespace gltf { struct Document; struct Primitive; } }
struct load_record;

namespace DoDeeDum
{

// The meshes of a glTF document as Primitives that read straight out of the document's buffers, which must
// outlive them. This is the one place the document's accessors, views, index values and primitive modes are
// checked: nullopt with the reason in `record.validation`, or a Mesh whose every read is in range.
std::optional<std::vector<Mesh>> GetMeshes(fx::gltf::Document const& doc, load_record& record);
std::optional<Mesh> GetMesh(fx::gltf::Document const& doc, int32_t mesh_id, load_record& record);

}

#endif // DODEEDUM_FXGLTF_BRIDGE_H
