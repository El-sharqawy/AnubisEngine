#define GLM_FORCE_DEPTH_ZERO_TO_ONE
#include <doctest/doctest.h>

#include "MathPCH.h"
#include "EngineMathMatrix.h"
#include "Matrix4x4.h"
#include "Vector3.h"
#include "Vector4.h"
#include "PrespectiveProjection.h"
#include "OrthographicProjection.h"
#include "Ray.h"

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

namespace
{
	constexpr float kEps = 1e-4f;
}

TEST_CASE("Projections - PerspectiveRH (Zero-to-One depth)")
{
	SPersProjInfo info{};
	info.FOV = EngineMath::ToRadians(60.0f);
	info.Width = 1920.0f;
	info.Height = 1080.0f;
	info.zNear = 0.1f;
	info.zFar = 100.0f;

	SMatrix4x4 proj = EngineMath::PerspectiveRH(info);

	SUBCASE("Matches glm::perspectiveRH (with GLM_FORCE_DEPTH_ZERO_TO_ONE)")
	{
		glm::mat4 glmProj = glm::perspectiveRH(info.FOV, info.Width / info.Height, info.zNear, info.zFar);
		for (int c = 0; c < 4; ++c)
		{
			for (int r = 0; r < 4; ++r)
			{
				CHECK(proj[c][r] == doctest::Approx(glmProj[c][r]).epsilon(kEps));
			}
		}
	}

	SUBCASE("Near plane maps to NDC z = 0 and Far plane maps to NDC z = 1")
	{
		SVector3Df nearPt = EngineMath::TransformPointPerspective(proj, SVector3Df(0.0f, 0.0f, -info.zNear));
		SVector3Df farPt = EngineMath::TransformPointPerspective(proj, SVector3Df(0.0f, 0.0f, -info.zFar));

		CHECK(nearPt.x == doctest::Approx(0.0f).epsilon(kEps));
		CHECK(nearPt.y == doctest::Approx(0.0f).epsilon(kEps));
		CHECK(nearPt.z == doctest::Approx(0.0f).epsilon(kEps));

		CHECK(farPt.x == doctest::Approx(0.0f).epsilon(kEps));
		CHECK(farPt.y == doctest::Approx(0.0f).epsilon(kEps));
		CHECK(farPt.z == doctest::Approx(1.0f).epsilon(kEps));
	}
}

TEST_CASE("Projections - OrthographicRH")
{
	SOrthoProjInfo ortho{};
	ortho.Left = -10.0f;
	ortho.Right = 10.0f;
	ortho.Bottom = -5.0f;
	ortho.Top = 5.0f;
	ortho.zNear = 1.0f;
	ortho.zFar = 101.0f;

	SMatrix4x4 proj = EngineMath::OrthographicRH(ortho);

	// Center of orthographic box maps to (0, 0, ...)
	SVector3Df minCorner = EngineMath::TransformPoint(proj, SVector3Df(-10.0f, -5.0f, -1.0f));
	SVector3Df maxCorner = EngineMath::TransformPoint(proj, SVector3Df(10.0f, 5.0f, -101.0f));

	CHECK(minCorner.x == doctest::Approx(-1.0f).epsilon(kEps));
	CHECK(minCorner.y == doctest::Approx(-1.0f).epsilon(kEps));
	CHECK(maxCorner.x == doctest::Approx(1.0f).epsilon(kEps));
	CHECK(maxCorner.y == doctest::Approx(1.0f).epsilon(kEps));

	// Verify depth range consistency (near -> 0 or -1, far -> 1)
	CHECK(maxCorner.z == doctest::Approx(1.0f).epsilon(kEps));
}

TEST_CASE("Geometry - Ray-Triangle Intersection")
{
	SVector3Df v0(-1.0f, -1.0f, 0.0f);
	SVector3Df v1(1.0f, -1.0f, 0.0f);
	SVector3Df v2(0.0f, 1.0f, 0.0f);

	SUBCASE("Ray hits triangle center")
	{
		SRay ray(SVector3Df(0.0f, 0.0f, 5.0f), SVector3Df(0.0f, 0.0f, -1.0f));
		float dist = 0.0f;
		CHECK(EngineMath::IntersectRayTriangle(ray, v0, v1, v2, dist));
		CHECK(dist == doctest::Approx(5.0f).epsilon(kEps));
	}

	SUBCASE("Ray misses triangle")
	{
		SRay ray(SVector3Df(5.0f, 5.0f, 5.0f), SVector3Df(0.0f, 0.0f, -1.0f));
		float dist = 0.0f;
		CHECK_FALSE(EngineMath::IntersectRayTriangle(ray, v0, v1, v2, dist));
	}

	SUBCASE("Ray pointing away does not hit")
	{
		SRay ray(SVector3Df(0.0f, 0.0f, 5.0f), SVector3Df(0.0f, 0.0f, 1.0f));
		float dist = 0.0f;
		CHECK_FALSE(EngineMath::IntersectRayTriangle(ray, v0, v1, v2, dist));
	}
}
