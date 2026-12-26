#include <doctest/doctest.h>

#include "MathPCH.h"
#include "EngineMathMatrix.h"
#include "EngineMathQuaternion.h"
#include "EngineMathVectors.h"
#include "Quaternion.h"
#include "Matrix4x4.h"
#include "Vector3.h"

#include <cmath>

namespace
{
	constexpr float kEps = 1e-4f;

	void ExpectQuatNear(const SQuaternion& a, const SQuaternion& b, float eps = kEps)
	{
		// Account for double-cover (q and -q represent the same rotation)
		float dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
		float sign = (dot < 0.0f) ? -1.0f : 1.0f;
		CHECK(a.w == doctest::Approx(sign * b.w).epsilon(eps));
		CHECK(a.x == doctest::Approx(sign * b.x).epsilon(eps));
		CHECK(a.y == doctest::Approx(sign * b.y).epsilon(eps));
		CHECK(a.z == doctest::Approx(sign * b.z).epsilon(eps));
	}

	void ExpectVec3Near(const SVector3Df& actual, const SVector3Df& expected, float eps = kEps)
	{
		CHECK(actual.x == doctest::Approx(expected.x).epsilon(eps));
		CHECK(actual.y == doctest::Approx(expected.y).epsilon(eps));
		CHECK(actual.z == doctest::Approx(expected.z).epsilon(eps));
	}
}

TEST_CASE("Quaternion - Identity, Norm, Conjugate, Multiply")
{
	SQuaternion id = EngineMath::Identity();
	CHECK(id.w == doctest::Approx(1.0f));
	CHECK(id.x == doctest::Approx(0.0f));
	CHECK(id.y == doctest::Approx(0.0f));
	CHECK(id.z == doctest::Approx(0.0f));
	CHECK(EngineMath::Length(id) == doctest::Approx(1.0f));

	SQuaternion q(2.0f, 1.0f, -2.0f, 3.0f);
	SQuaternion qn = EngineMath::Normalize(q);
	CHECK(EngineMath::Length(qn) == doctest::Approx(1.0f).epsilon(kEps));

	SQuaternion qc = EngineMath::Conjugate(qn);
	SQuaternion prod = EngineMath::Multiply(qn, qc);
	ExpectQuatNear(prod, id);
}

TEST_CASE("Quaternion - AxisAngle and Vector Rotation")
{
	SUBCASE("90 deg around Z rotates +X to +Y")
	{
		SQuaternion qz = EngineMath::FromZRotation(90.0f, true);
		SVector3Df v(1.0f, 0.0f, 0.0f);
		SVector3Df rotated = EngineMath::Rotate(qz, v);
		ExpectVec3Near(rotated, SVector3Df(0.0f, 1.0f, 0.0f));

		SVector3Df rotated2 = EngineMath::RotateVec(qz, v);
		ExpectVec3Near(rotated2, SVector3Df(0.0f, 1.0f, 0.0f));
	}

	SUBCASE("FromAxisAngle / ToAxisAngle round-trip")
	{
		SVector3Df axis = EngineMath::Normalize(SVector3Df(1.0f, 2.0f, -1.0f));
		float angleRad = EngineMath::ToRadians(72.5f);
		SQuaternion q = EngineMath::FromAxisAngle(axis, angleRad, false);

		SVector3Df outAxis;
		float outAngle = EngineMath::ToAxisAngle(q, outAxis, true);

		CHECK(outAngle == doctest::Approx(angleRad).epsilon(kEps));
		ExpectVec3Near(outAxis, axis);
	}
}

TEST_CASE("Quaternion - Matrix4 and Euler Conversions")
{
	SUBCASE("ToMatrix4 matches Rotate on vectors")
	{
		SVector3Df axis = EngineMath::Normalize(SVector3Df(0.3f, 0.8f, -0.5f));
		SQuaternion q = EngineMath::FromAxisAngle(axis, 53.0f, true);
		SMatrix4x4 m = EngineMath::ToMatrix4(q);

		SVector3Df p(2.5f, -1.0f, 4.0f);
		SVector3Df rQuat = EngineMath::Rotate(q, p);
		SVector3Df rMat = EngineMath::TransformDirection(m, p);
		ExpectVec3Near(rQuat, rMat);

		SQuaternion qBack = EngineMath::FromMatrix4(m);
		ExpectQuatNear(qBack, q);
	}

	SUBCASE("FromEulerZYX / ToEulerZYX round-trip")
	{
		SVector3Df eulerRad(
			EngineMath::ToRadians(15.0f),
			EngineMath::ToRadians(-30.0f),
			EngineMath::ToRadians(45.0f)
		);
		SQuaternion q = EngineMath::FromEulerZYX(eulerRad);
		SVector3Df outEuler = EngineMath::ToEulerZYX(q);
		ExpectVec3Near(outEuler, eulerRad);
	}
}

TEST_CASE("Quaternion - Slerp")
{
	SQuaternion q0 = EngineMath::Identity();
	SQuaternion q90 = EngineMath::FromYRotation(90.0f, true);

	SUBCASE("Endpoints t=0 and t=1")
	{
		ExpectQuatNear(EngineMath::Slerp(q0, q90, 0.0f), q0);
		ExpectQuatNear(EngineMath::Slerp(q0, q90, 1.0f), q90);
	}

	SUBCASE("Midpoint t=0.5 gives 45 deg rotation and unit length")
	{
		SQuaternion qMid = EngineMath::Slerp(q0, q90, 0.5f);
		CHECK(EngineMath::Length(qMid) == doctest::Approx(1.0f).epsilon(kEps));

		SQuaternion q45 = EngineMath::FromYRotation(45.0f, true);
		ExpectQuatNear(qMid, q45);
	}

	SUBCASE("Shortest path when target is negated (-q)")
	{
		SQuaternion q90Neg(-q90.w, -q90.x, -q90.y, -q90.z);
		SQuaternion qMid = EngineMath::Slerp(q0, q90Neg, 0.5f);
		CHECK(EngineMath::Length(qMid) == doctest::Approx(1.0f).epsilon(kEps));

		SQuaternion q45 = EngineMath::FromYRotation(45.0f, true);
		ExpectQuatNear(qMid, q45);
	}

	SUBCASE("Nearly identical quaternions do not produce NaN")
	{
		SQuaternion qNear = EngineMath::FromYRotation(1e-6f, false);
		SQuaternion qMid = EngineMath::Slerp(q0, qNear, 0.5f);
		CHECK_FALSE(std::isnan(qMid.w));
		CHECK_FALSE(std::isnan(qMid.x));
		CHECK_FALSE(std::isnan(qMid.y));
		CHECK_FALSE(std::isnan(qMid.z));
		CHECK(EngineMath::Length(qMid) == doctest::Approx(1.0f).epsilon(kEps));
	}
}
