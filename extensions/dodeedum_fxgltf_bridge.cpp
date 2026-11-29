#include "dodeedum_fxgltf_bridge.h"
#include "fx/gltf.h"
#include <cassert>
#include <span>
#include <string>
#include <vector>

namespace
{
using Accessor = fx::gltf::Accessor;
using Path = std::vector<std::string>;

// An accessor resolved to its bytes: `data` is the first element, `available` the bytes from there to the
// end of its buffer view.
struct AccessorBytes
{
	Accessor const* accessor;
	fx::gltf::BufferView const* view;
	uint8_t const* data;
	uint64_t available;
};

std::string IndexSegment(size_t index)
{
	return "[" + std::to_string(index) + "]";
}

bool Fail(DoDeeDum::MeshDefects& defects, Path const& path, std::string&& what)
{
	defects.push_back({path, std::move(what)});
	return false;
}

bool Resolve(fx::gltf::Document const& doc, uint32_t accessorIdx, AccessorBytes& out, DoDeeDum::MeshDefects& defects, Path const& path)
{
	if(accessorIdx >= doc.accessors.size())
	{
		return Fail(defects, path, "accessor " + std::to_string(accessorIdx) + " does not exist");
	}
	Accessor const& accessor = doc.accessors[accessorIdx];
	if(accessor.bufferView < 0 || uint32_t(accessor.bufferView) >= doc.bufferViews.size())
	{
		return Fail(defects, path, "accessor has no buffer view (sparse and zero-filled accessors are not read)");
	}
	auto const& view = doc.bufferViews[accessor.bufferView];
	if(view.buffer < 0 || uint32_t(view.buffer) >= doc.buffers.size())
	{
		return Fail(defects, path, "buffer view names a buffer that does not exist");
	}
	auto const& buffer = doc.buffers[view.buffer];
	if(uint64_t(view.byteOffset) + view.byteLength > buffer.data.size())
	{
		return Fail(defects, path, "buffer view extends past the end of its buffer");
	}
	if(accessor.byteOffset > view.byteLength)
	{
		return Fail(defects, path, "accessor offset is past the end of its buffer view");
	}
	if(accessor.GetComponentSizeInBytes() == 0 || accessor.GetNoComponentsInType() == 0)
	{
		return Fail(defects, path, "accessor has no component type or no element type");
	}

	out.accessor = &accessor;
	out.view = &view;
	out.data = reinterpret_cast<uint8_t const*>(buffer.data.data()) + view.byteOffset + accessor.byteOffset;
	out.available = uint64_t(view.byteLength) - accessor.byteOffset;
	return true;
}

// A vertex attribute with at least `minCount` elements, every one of which MeshAttrib may read.
bool Attribute(fx::gltf::Document const& doc, uint32_t accessorIdx, uint64_t minCount, DoDeeDum::MeshAttrib& out, DoDeeDum::MeshDefects& defects, Path const& path)
{
	AccessorBytes bytes{};
	if(!Resolve(doc, accessorIdx, bytes, defects, path))
	{
		return false;
	}
	Accessor const& accessor = *bytes.accessor;
	uint32_t const components = accessor.GetNoComponentsInType();
	if(accessor.type == Accessor::Type::Mat2 || accessor.type == Accessor::Type::Mat3 || accessor.type == Accessor::Type::Mat4 || components > 4)
	{
		return Fail(defects, path, "vertex attribute is a matrix");
	}
	if(accessor.count < minCount)
	{
		return Fail(defects, path, "attribute has " + std::to_string(accessor.count) + " elements but the primitive has " + std::to_string(minCount) + " vertices");
	}

	uint64_t const elementBytes = uint64_t(accessor.GetComponentSizeInBytes()) * components;
	uint64_t const stride = bytes.view->byteStride ? bytes.view->byteStride : elementBytes;
	if(stride > UINT16_MAX)
	{
		return Fail(defects, path, "buffer view stride " + std::to_string(stride) + " does not fit 16 bits");
	}
	if(accessor.count > 0 && (uint64_t(accessor.count) - 1) * stride + elementBytes > bytes.available)
	{
		return Fail(defects, path, "attribute elements extend past the end of the buffer view");
	}

	out = {};
	out.src = const_cast<uint8_t*>(bytes.data);
	out.byteLength = bytes.available;
	out.type = DoDeeDum::AttribType(accessor.componentType);
	out.size = components;
	out.normalized = accessor.normalized;
	out.stride = uint16_t(stride);
	out.offset = 0; // Already accounted for in the data pointer
	return true;
}

// The three triangle modes; GetMesh skips every other mode before it gets here.
DoDeeDum::GeomType gltfToUtilityGeometry(fx::gltf::Primitive::Mode mode)
{
	switch(mode)
	{
	case fx::gltf::Primitive::Mode::TriangleStrip: return DoDeeDum::GeomType::TRIANGLE_STRIP;
	case fx::gltf::Primitive::Mode::TriangleFan: return DoDeeDum::GeomType::TRIANGLE_FAN;
	default:
		assert(mode == fx::gltf::Primitive::Mode::Triangles && "GetMesh passes only the three triangle modes");
		return DoDeeDum::GeomType::TRIANGLES;
	}
}

bool Primitive_Factory(fx::gltf::Document const& document, fx::gltf::Primitive const& primitive, DoDeeDum::Primitive& p, DoDeeDum::MeshDefects& defects, Path const& primitivePath)
{
	Path path = primitivePath;
	auto positionIter = primitive.attributes.find("POSITION");
	auto jointsIter = primitive.attributes.find("JOINTS_0");
	auto weightsIter = primitive.attributes.find("WEIGHTS_0");

	if(positionIter == primitive.attributes.end() ||
		jointsIter == primitive.attributes.end() ||
		weightsIter == primitive.attributes.end())
	{
		return Fail(defects, path, "required vertex attributes (POSITION, JOINTS_0, WEIGHTS_0) not found");
	}

	path.push_back("attributes");
	path.push_back("POSITION");
	DoDeeDum::MeshAttrib position;
	if(!Attribute(document, positionIter->second, 0, position, defects, path))
	{
		// Nothing below can be sized without the vertex count.
		return false;
	}
	uint64_t const noVerts = document.accessors[positionIter->second].count;

	p = {};
	p.position = ([position](uint32_t i) { return position.readf(i); });

	bool ok = true;
	int counter = 0;
	while(jointsIter != primitive.attributes.end() && weightsIter != primitive.attributes.end())
	{
		DoDeeDum::MeshAttrib joints, weights;
		path.back() = "JOINTS_" + std::to_string(counter);
		bool const jointsOk = Attribute(document, jointsIter->second, noVerts, joints, defects, path);
		path.back() = "WEIGHTS_" + std::to_string(counter);
		bool const weightsOk = Attribute(document, weightsIter->second, noVerts, weights, defects, path);
		if(!jointsOk || !weightsOk)
		{
			ok = false;
			++counter;
			jointsIter = primitive.attributes.find("JOINTS_" + std::to_string(counter));
			weightsIter = primitive.attributes.find("WEIGHTS_" + std::to_string(counter));
			continue;
		}

		p.skin.push_back({
			.joints=([joints](uint32_t i) { return joints.readi(i); }),
			.weights=([weights](uint32_t i) { return weights.readf(i); })
		});

		++counter;
		jointsIter = primitive.attributes.find("JOINTS_" + std::to_string(counter));
		weightsIter = primitive.attributes.find("WEIGHTS_" + std::to_string(counter));
	}
	path.resize(path.size() - 2);

	p.indices.no_verts = noVerts;
	p.indices.geometry_type = gltfToUtilityGeometry(primitive.mode);

	if(primitive.indices >= 0)
	{
		path.push_back("indices");
		AccessorBytes bytes{};
		if(!Resolve(document, uint32_t(primitive.indices), bytes, defects, path))
		{
			return false;
		}
		Accessor const& accessor = *bytes.accessor;
		auto const type = accessor.componentType;
		if(accessor.type != Accessor::Type::Scalar ||
			(type != Accessor::ComponentType::UnsignedByte && type != Accessor::ComponentType::UnsignedShort && type != Accessor::ComponentType::UnsignedInt))
		{
			return Fail(defects, path, "index accessor is not an unsigned scalar");
		}
		if(uint64_t(accessor.count) * accessor.GetComponentSizeInBytes() > bytes.available)
		{
			return Fail(defects, path, "indices extend past the end of the buffer view");
		}

		p.indices.index_array_buffer = bytes.data;
		p.indices.index_type = DoDeeDum::AttribType(type);
		p.indices.no_indices = accessor.count;

		// Every index is a vertex that the attributes above hold; get_tri and for_each_index rely on this.
		for(uint32_t i = 0; i < accessor.count; ++i)
		{
			if(p.indices.read_index(i) >= noVerts)
			{
				// One entry stands for the primitive's indices; the first bad one is named.
				return Fail(defects, path, "index " + std::to_string(i) + " names a vertex past the " + std::to_string(noVerts) + " the primitive has");
			}
		}
	}

	if(uint32_t(primitive.material) < document.materials.size())
	{
		auto & mat = document.materials[primitive.material];
		p.isDoubleSided = mat.doubleSided;
		p.hasAlpha = mat.alphaMode != fx::gltf::Material::AlphaMode::Opaque;
	}

	return ok;
}

}

std::optional<DoDeeDum::Mesh> DoDeeDum::GetMesh(fx::gltf::Document const& doc, int32_t i, DoDeeDum::MeshDefects& defects)
{
	Path path{"meshes", IndexSegment(size_t(i))};
	if(i < 0 || uint32_t(i) >= doc.meshes.size())
	{
		Fail(defects, path, "mesh does not exist");
		return std::nullopt;
	}

	Mesh mesh;
	mesh.reserve(doc.meshes[i].primitives.size());
	path.push_back("primitives");
	path.push_back({});
	bool ok = true;

	for(auto k = 0u; k < doc.meshes[i].primitives.size(); ++k)
	{
		auto const& primitive = doc.meshes[i].primitives[k];
		switch(primitive.mode)
		{
		default:
			break;

		case fx::gltf::Primitive::Mode::Triangles:
		case fx::gltf::Primitive::Mode::TriangleStrip:
		case fx::gltf::Primitive::Mode::TriangleFan:
			path.back() = IndexSegment(k);
			ok &= Primitive_Factory(doc, primitive, mesh.emplace_back(), defects, path);
			break;
		}
	}

	if(!ok)
	{
		return std::nullopt;
	}
	return mesh;
}

std::optional<std::vector<DoDeeDum::Mesh>> DoDeeDum::GetMeshes(fx::gltf::Document const& doc, DoDeeDum::MeshDefects& defects)
{
	std::vector<DoDeeDum::Mesh> r;
	r.reserve(doc.meshes.size());

	for(auto i = 0u; i < doc.meshes.size(); ++i)
	{
		auto mesh = GetMesh(doc, i, defects);
		if(!mesh)
		{
			return std::nullopt;
		}
		r.push_back(std::move(*mesh));
	}

	return r;
}
