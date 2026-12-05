#include "dodeedum.h"
#include "dodeedum_mesh.h"
#include "dodeedum_meshedges.h"
#include "dodeedum_project2d.h"
#include "dodeedum_quadtree.h"
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <map>

#include "../thirdparty/CDT/CDT/include/CDT.h"

#ifndef __unused__
#if defined(__GNUC__) || defined(__clang__)
#define __unused __attribute__((unused))
#else
#define __unused
#endif
#endif


static DoDeeDum::Silhouette GetSilhouette(std::vector<glm::vec2> && points, std::vector<glm::uvec3> && triangulation, bool get_second_moment);

/// Get edge first vertex
inline auto edge_get_v1(const std::pair<uint32_t, uint32_t>& e) { return std::min(e.first, e.second); }
inline auto edge_get_v2(const std::pair<uint32_t, uint32_t>& e) { return std::max(e.first, e.second); }

DoDeeDum::Silhouette DoDeeDum::GetSilhouette(Input const& in)
{	
	glm::mat4 functional_projection = in.projection * 
			glm::mat4(
				in.scale.x, 0, 0, 0, 
				0, in.scale.y, 0, 0, 
				0, 0, in.scale.z, 0,
				0, 0, 0, 1);
	
	// functional_projection * scale * in.projection			
	glm::mat4 scale = functional_projection * glm::inverse(in.projection);

	ProjectedMesh projected(in.mesh, in.projection, in.pose, in.joints);
	(glm::vec2&)(functional_projection[3].x) += projected.translated_by;
	
	MeshEdges edges = MeshEdges::Perimiter(projected);
	
	for(auto & p : edges.points)
	{
		glm::vec4 v = scale * glm::vec4(p, 0, 1);
		p = (glm::vec2&)v * (v.w? 1.f / v.w : 1.f);
	}
		
	auto perimiter  = edges.GetPerimiter();	
	
	auto s = GetSilhouette(std::move(edges.points), perimiter.indices, perimiter.loops, in.getSecondMoment);	
	s.projection = functional_projection;
	
	return s;
}

DoDeeDum::Silhouette DoDeeDum::GetSilhouette(std::vector<glm::vec2> && points, std::span<uint32_t> edges,  std::span<std::pair<uint32_t, uint32_t>> loops, bool get_second_moment)
{
	// CDT is built without exceptions, so what it would throw it terminates on: a repeated
	// point, a zero-length edge, a loop edge that crosses another. Authored silhouettes have
	// all three, so the points are made unique and the loops clean before CDT sees them, and
	// crossings are split into new vertices instead of refused.
	constexpr uint32_t kDropped = ~0u;
	std::vector<glm::vec2> unique;
	std::vector<uint32_t> remap(points.size(), kDropped);
	{
		std::map<std::pair<float, float>, uint32_t> seen;
		for(size_t i = 0; i < points.size(); ++i)
		{
			if(!std::isfinite(points[i].x) || !std::isfinite(points[i].y))
			{
				continue;
			}
			auto const inserted = seen.try_emplace({points[i].x, points[i].y}, uint32_t(unique.size()));
			if(inserted.second)
			{
				unique.push_back(points[i]);
			}
			remap[i] = inserted.first->second;
		}
	}

	std::vector<std::vector<uint32_t>> rings;
	for(auto const& loop : loops)
	{
		std::vector<uint32_t> ring;
		bool usable = true;
		for(uint32_t k = 0; k < loop.second; ++k)
		{
			uint32_t const v = remap[edges[loop.first + k]];
			if(v == kDropped)
			{
				usable = false;
				break;
			}
			if(ring.empty() || ring.back() != v)
			{
				ring.push_back(v);
			}
		}
		if(usable && ring.size() > 1 && ring.front() == ring.back())
		{
			ring.pop_back();
		}
		if(usable && ring.size() >= 3)
		{
			rings.push_back(std::move(ring));
		}
	}

	std::vector<glm::uvec3> triangulation;
	if(!rings.empty())
	{
		CDT::Triangulation<float> cdt(CDT::VertexInsertionOrder::Auto, CDT::IntersectingConstraintEdges::TryResolve, 0.f);

		static_assert(sizeof(glm::vec2) == sizeof(CDT::V2d<float>));
		cdt.insertVertices((std::vector<CDT::V2d<float>>&)unique);

		for(auto const& ring : rings)
		{
			cdt.insertEdges(
				ring.begin(),
				ring.end(),
				[](uint32_t const& it)  { return it; },
				[&ring](uint32_t const& it) { return ring[((&it - ring.data())+1)%ring.size()]; }
			);
		}
		cdt.eraseOuterTrianglesAndHoles();

		// Crossings were split, so CDT holds more vertices than went in.
		unique.resize(cdt.vertices.size());
		for(size_t i = 0; i < cdt.vertices.size(); ++i)
		{
			unique[i] = glm::vec2(cdt.vertices[i].x, cdt.vertices[i].y);
		}

		triangulation.reserve(cdt.triangles.size());
		for(auto i = 0u; i < cdt.triangles.size(); ++i)
		{
			triangulation.push_back({
				cdt.triangles[i].vertices[0],
				cdt.triangles[i].vertices[1],
				cdt.triangles[i].vertices[2]
			});

			assert(cdt.triangles[i].vertices[0] < unique.size());
			assert(cdt.triangles[i].vertices[1] < unique.size());
			assert(cdt.triangles[i].vertices[2] < unique.size());
		}
	}

	return ::GetSilhouette(std::move(unique), std::move(triangulation), get_second_moment);
}

static DoDeeDum::Silhouette GetSilhouette(std::vector<glm::vec2> && points, std::vector<glm::uvec3> && triangulation, bool get_second_moment)
{
	DoDeeDum::Silhouette s;
	s.points = std::move(points);
	s.delauny_triangulation = std::move(triangulation);
	
	// just assume the triangulation field was filled somehow.. 

    s.area = 0.0;
    glm::vec2 weighted_center(0.0f, 0.0f);
    
    for (const auto& tri : s.delauny_triangulation)
    {
        const glm::vec2& p0 = s.points[tri.x];
        const glm::vec2& p1 = s.points[tri.y];
        const glm::vec2& p2 = s.points[tri.z];
        
        // Signed area of triangle
        double triangle_area = 0.5 * ((p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y));
        s.area += triangle_area;
        
        glm::vec2 triangle_centroid = (p0 + p1 + p2) / 3.0f;
        
        weighted_center += triangle_centroid * static_cast<float>(triangle_area);
    }
    
    s.area = std::abs(s.area);
    s.center = s.area > 0.0 ? weighted_center / static_cast<float>(s.area) : glm::vec2(0.0f);
        
    // Calculate second moment if requested
    if (get_second_moment)
    {
        s.area2ndMoment = {0.0f, 0.0f, 0.0f};
        
        for (const auto& tri : s.delauny_triangulation)
        {
            const glm::vec2& p0 = s.points[tri.x];
            const glm::vec2& p1 = s.points[tri.y];
            const glm::vec2& p2 = s.points[tri.z];
            
            double triangle_area = 0.5 * ((p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y));
            
            // Translate to center
            glm::vec2 q0 = p0 - s.center;
            glm::vec2 q1 = p1 - s.center;
            glm::vec2 q2 = p2 - s.center;
            
            // Second moment integrals for a triangle (using standard formulas)
            float Ixx = (q0.y*q0.y + q1.y*q1.y + q2.y*q2.y + q0.y*q1.y + q1.y*q2.y + q2.y*q0.y) / 6.0f;
            float Iyy = (q0.x*q0.x + q1.x*q1.x + q2.x*q2.x + q0.x*q1.x + q1.x*q2.x + q2.x*q0.x) / 6.0f;
            float Ixy = (2*q0.x*q0.y + 2*q1.x*q1.y + 2*q2.x*q2.y + q0.x*q1.y + q1.x*q0.y + 
                         q1.x*q2.y + q2.x*q1.y + q2.x*q0.y + q0.x*q2.y) / 12.0f;
            
            s.area2ndMoment.xx += Ixx * static_cast<float>(triangle_area);
            s.area2ndMoment.yy += Iyy * static_cast<float>(triangle_area);
            s.area2ndMoment.xy += Ixy * static_cast<float>(triangle_area);
        }
    }
    
    return s;
}
    

// measure the longest distance along the silhouette that crosses the given line segment. 
DoDeeDum::Silhouette::Measurement DoDeeDum::Silhouette::MeasureWidth(glm::vec2 const& axis, glm::vec2 const& point, glm::vec2 const& dir, double min, double max) const
{
    Measurement result;
    result.length = 0.0;
    
    for(auto i = 0u; i < points.size(); ++i)
    {
        for(auto j = i+1; j < points.size(); ++j)
        {
			if(i == 1 && j == 8)
			{
				int break_point = 0;
				++break_point;
			}
        
            // Find where the line segment between points[i] and points[j] 
            // crosses the line defined by point and dir
            
            glm::dvec2 segDir = glm::dvec2(points[j]) - glm::dvec2(points[i]);
            glm::dvec2 toStart = glm::dvec2(points[j]) - glm::dvec2(point);
            
            // Solve for intersection: point + t*dir = points[i] + s*segDir
            // This gives us: toStart + s*segDir = t*dir
            // Using cross product to solve: s = (toStart × dir) / (segDir × dir)
            
            double denom = segDir.x * dir.y - segDir.y * dir.x; // cross product
            
            // stuff is very small, rely on the s check to deal with things that are weird.
            if(std::abs(denom) == 0.0) continue;
            
            double s = (toStart.x * dir.y - toStart.y * dir.x) / denom;
            
            // Check if intersection is on the segment between i and j
            if(s < 0.0 || s > 1.0)
                continue;
            
            // Find t (position along the dir line)
            double t = (toStart.x * segDir.y - toStart.y * segDir.x) / (-denom);
            
            // Check if intersection point is within [min, max] range
            if(t < min || t > max)
                continue;
            
            // Calculate distance between the two points along the axis direction
            double distance = std::abs(glm::dot(points[i] - points[j], axis));
            
            // Update if this is the longest distance found
            if(distance > result.length)
            {
                result.length = distance;
                result.points = {i, j};
            }
        }
    }
    
    return result;
}


