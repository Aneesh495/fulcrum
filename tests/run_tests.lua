local runner = require("tests.test_framework")

-- Core math suites
require("tests.test_vec3")
require("tests.test_quat")
require("tests.test_mat3")
require("tests.test_matrix")
require("tests.test_decomp")
require("tests.test_spatial")
require("tests.test_so3")
require("tests.test_se3")
require("tests.test_autodiff")
require("tests.test_polynomial")

-- Dynamics suites
require("tests.test_joint")
require("tests.test_kinematics")
require("tests.test_jacobians")
require("tests.test_rnea")
require("tests.test_crba")
require("tests.test_aba")
require("tests.test_operational_space")

-- Integrators suites
require("tests.test_symplectic")
require("tests.test_forest_ruth")
require("tests.test_lie_group_integrator")
require("tests.test_gauss_legendre")

-- Contact suites
require("tests.test_lemke")
require("tests.test_pgs")
require("tests.test_bilateral")

-- Geometry suites
require("tests.test_shapes")
require("tests.test_gjk")
require("tests.test_epa")
require("tests.test_bvh")
require("tests.test_ccd")
require("tests.test_ilqr")
require("tests.test_collocation")
require("tests.test_urdf_parser")
require("tests.test_models")
require("tests.test_viz")
require("tests.test_exporters")
require("tests.test_c_accelerator")

runner.suite("Core Framework Initialization")
runner.test("Version metadata check", function()
  local ver = require("fulcrum.version")
  runner.assert_equal(ver.major, 1, "Major version")
  runner.assert_equal(ver.minor, 0, "Minor version")
  runner.assert_equal(ver.patch, 1, "Patch version")
  runner.assert_equal(ver.string, "1.0.1", "Version string")
  runner.assert_equal(require("fulcrum")._VERSION, ver.string, "Top-level version matches release metadata")
  runner.assert_equal(ver.codename, "Lagrange", "Version codename")
end)

runner.run()
