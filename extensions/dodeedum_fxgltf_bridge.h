#ifndef DODEEDUM_FXGLTF_BRIDGE_H
#define DODEEDUM_FXGLTF_BRIDGE_H
#include "../include/dodeedum_mesh.h"
#include <optional>
#include <string>
#include <vector>

namespace fx { namespace gltf { struct Document; struct Primitive; } }
namespace DoDeeDum
{

// One thing wrong in the glTF document: where (keys and "[n]" index segments from the document root) and what.
struct MeshDefect
{
	std::vector<std::string> path;
	std::string what;
};
using MeshDefects = std::vector<MeshDefect>;

// The meshes of a glTF document as Primitives that read straight out of the document's buffers, which must
// outlive them. This is the one place the document's accessors, views, index values and primitive modes are
// checked: nullopt with every defect found in `defects`, or a Mesh whose every read is in range.
std::optional<std::vector<Mesh>> GetMeshes(fx::gltf::Document const& doc, MeshDefects& defects);
std::optional<Mesh> GetMesh(fx::gltf::Document const& doc, int32_t mesh_id, MeshDefects& defects);

}

#endif // DODEEDUM_FXGLTF_BRIDGE_H
