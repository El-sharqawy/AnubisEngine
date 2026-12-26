#include <doctest/doctest.h>

#include "MathPCH.h"
#include "EngineMathMatrix.h"
#include "EngineMathQuaternion.h"
#include "EngineMathVectors.h"
#include "Matrix4x4.h"
#include "Vector3.h"
#include "Vector4.h"
#include "Quaternion.h"

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <cmath>

namespace
{
	constexpr float kEps = 1e-4f;

	void ExpectMat4Near(const SMatrix4x4& actual, const SMatrix4x4& expected, float eps = kEps)
	{
		for (int col = 0; col < 4; ++col)
		{
			for (int row = 0; row < 4; ++row)
			{
				CHECK(actual[col][row] == doctest::Approx(expected[col][row]).epsilon(eps));
			}
		}
	}

	void ExpectVec3Near(const SVector3Df& actual, const SVector3Df& expected, float eps = kEps)
	{
		CHECK(actual.x == doctest::Approx(expected.x).epsilon(eps));
		CHECK(actual.y == doctest::Approx(expected.y).epsilon(eps));
		CHECK(actual.z == doctest::Approx(expected.z).epsilon(eps));
	}
}

TEST_CASE("Matrix4x4 - Identity, Transpose, Determinant, Inverse")
{
	SUBCASE("Identity")
	{
		SMatrix4x4 id = EngineMath::IdentityMat4();
		for (int c = 0; c < 4; ++c)
		{
			for (int r = 0; r < 4; ++r)
			{
				CHECK(id[c][r] == doctest::Approx(c == r ? 1.0f : 0.0f));
			}
		}
		CHECK(EngineMath::Determinant(id) == doctest::Approx(1.0f));
	}

	SUBCASE("Transpose")
	{
		SMatrix4x4 m(
			1.0f, 2.0f, 3.0f, 4.0f,
			5.0f, 6.0f, 7.0f, 8.0f,
			9.0f, 10.0f, 11.0f, 12.0f,
			13.0f, 14.0f, 15.0f, 16.0f
		);
		SMatrix4x4 t = EngineMath::Transpose(m);
		for (int c = 0; c < 4; ++c)
		{
			for (int r = 0; r < 4; ++r)
			{
				CHECK(t[c][r] == doctest::Approx(m[r][c]));
			}
		}
	}

	SUBCASE("Inverse of general TRS matrix")
	{
		SMatrix4x4 t = EngineMath::Translate(3.0f, -4.0f, 5.5f);
		SMatrix4x4 r = EngineMath::RotateY(EngineMath::ToRadians(35.0f));
		SMatrix4x4 s = EngineMath::Scale(2.0f, 0.5f, 1.5f);
		SMatrix4x4 m = t * r * s;

		float det = EngineMath::Determinant(m);
		CHECK(det == doctest::Approx(2.0f * 0.5f * 1.5f).epsilon(kEps));

		SMatrix4x4 inv = EngineMath::Inverse(m);
		SMatrix4x4 prod = m * inv;
		ExpectMat4Near(prod, EngineMath::IdentityMat4());
	}

	SUBCASE("Inverse of singular matrix returns zero matrix")
	{
		SMatrix4x4 zero(0.0f);
		CHECK(EngineMath::Determinant(zero) == doctest::Approx(0.0f));
		SMatrix4x4 inv = EngineMath::Inverse(zero);
		ExpectMat4Near(inv, SMatrix4x4(0.0f));
	}
}

TEST_CASE("Matrix4x4 - TransformPoint and TransformDirection")
{
	SMatrix4x4 t = EngineMath::Translate(10.0f, 20.0f, 30.0f);
	SMatrix4x4 r = EngineMath::RotateZ(EngineMath::ToRadians(90.0f));
	SMatrix4x4 m = t * r;

	SUBCASE("Point is rotated then translated")
	{
		SVector3Df p(1.0f, 0.0f, 0.0f);
		SVector3Df out = EngineMath::TransformPoint(m, p);
		ExpectVec3Near(out, SVector3Df(10.0f, 21.0f, 30.0f));
	}

	SUBCASE("Direction ignores translation")
	{
		SVector3Df d(1.0f, 0.0f, 0.0f);
		SVector3Df out = EngineMath::TransformDirection(m, d);
		ExpectVec3Near(out, SVector3Df(0.0f, 1.0f, 0.0f));
	}
}

TEST_CASE("Matrix4x4 - LookAtRH")
{
	SVector3Df eye(0.0f, 0.0f, 5.0f);
	SVector3Df center(0.0f, 0.0f, 0.0f);
	SVector3Df up(0.0f, 1.0f, 0.0f);

	SMatrix4x4 view = EngineMath::LookAtRH(eye, center, up);

	// Origin should be 5 units in front of camera (-Z in RH view space)
	SVector3Df originInView = EngineMath::TransformPoint(view, SVector3Df(0.0f, 0.0f, 0.0f));
	ExpectVec3Near(originInView, SVector3Df(0.0f, 0.0f, -5.0f));

	// Eye position itself maps to (0, 0, 0) in view space
	SVector3Df eyeInView = EngineMath::TransformPoint(view, eye);
	ExpectVec3Near(eyeInView, SVector3Df(0.0f, 0.0f, 0.0f));

	// Compare against GLM lookAtRH
	glm::mat4 glmView = glm::lookAtRH(glm::vec3(0, 0, 5), glm::vec3(0, 0, 0), glm::vec3(0, 1, 0));
	for (int c = 0; c < 4; ++c)
	{
		for (int r = 0; r < 4; ++r)
		{
			CHECK(view[c][r] == doctest::Approx(glmView[c][r]).epsilon(kEps));
		}
	}
}

TEST_CASE("Matrix4x4 - ExtractTranslation and ExtractScale")
{
	SVector3Df pos(4.0f, -7.0f, 12.0f);
	SQuaternion rot = EngineMath::FromYRotation(45.0f, true);
	SVector3Df scale(2.0f, 3.0f, 4.0f);

	SMatrix4x4 model = EngineMath::GetModelMatrix(pos, rot, scale);

	ExpectVec3Near(EngineMath::ExtractTranslation(model), pos);
	ExpectVec3Near(EngineMath::ExtractScale(model), scale);
	CHECK(EngineMath::GetMaxAxisScale(model) == doctest::Approx(4.0f).epsilon(kEps));
}
