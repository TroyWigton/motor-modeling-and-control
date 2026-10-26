classdef PMSM_FOC_Tests < matlab.unittest.TestCase
%PMSM_FOC_TESTS Verification plan of the PMSM FOC design guide (Section 19) as unit tests.
%   Every test method runs one group of checks from pmsm_verify and asserts that each row passes.
%
%   Run everything:      results = runtests('PMSM_FOC_Tests')
%   Quick checks only:   results = runtests('PMSM_FOC_Tests','Tag','fast')
%   Closed-loop checks:  results = runtests('PMSM_FOC_Tests','Tag','closedloop')
%   Code generation:     results = runtests('PMSM_FOC_Tests','Tag','codegen')   (builds, takes minutes)
%
%   The expected numbers come from the guide's Section 19 reference results, analytic formulas, or the
%   independent MATLAB simulation in ref/pmsm_ref_sim.m. See pmsm_verify for the tolerance of each check.
    methods (TestClassSetup)
        function setupPaths(tc)
            root = fileparts(fileparts(mfilename('fullpath')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'models')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'tests')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'ref')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'data')));
            pmsm_build_dictionary('FloatType','double');           % the verification plan runs in double precision
        end
    end

    methods (Access = private)
        function check(tc, ids)
            T = pmsm_verify(ids, 'Verbose', false);
            for k = 1:height(T)
                tc.verifyTrue(T.Pass(k), sprintf('%s | %s | expected %.6g, measured %.6g (tolerance %.3g %s)', ...
                    T.ID(k), T.Check(k), T.Expected(k), T.Measured(k), T.Tolerance(k), T.Unit(k)));
            end
            tc.verifyGreaterThan(height(T), 0);
        end
    end

    methods (Test, TestTags = {'fast','transforms'})
        function T1_transformExample(tc),    tc.check("T1"); end
        function T1b_realisticPoint(tc),     tc.check("T1b"); end
        function T2_rotatingVector(tc),      tc.check("T2"); end
        function T3_roundTripAndPower(tc),   tc.check("T3"); end
    end

    methods (Test, TestTags = {'fast','plant'})
        function T4_plantOpenLoop(tc),       tc.check("T4"); end
    end

    methods (Test, TestTags = {'fast','blocks'})
        function U1_modulator(tc),           tc.check("U1"); end
        function U2_voltageLimit(tc),        tc.check("U2"); end
        function U3_currentLimit(tc),        tc.check("U3"); end
        function U4_angleAndSpeedPLL(tc),    tc.check("U4"); end
    end

    methods (Test, TestTags = {'closedloop'})
        function T5_currentStep(tc),         tc.check("T5"); end
        function T6_agreement(tc),           tc.check("T6"); end
        function T7_speedStepAndLoad(tc),    tc.check("T7"); end
        function T8_angleError(tc),          tc.check("T8"); end
        function T9_delayCompensation(tc),   tc.check("T9"); end
        function T10_voltageLimitAndFW(tc),  tc.check("T10"); end
        function T11_inverterEquivalence(tc),tc.check("T11"); end
        function T12_samplingInstant(tc),    tc.check("T12"); end
    end

    methods (Test, TestTags = {'closedloop','slow'})
        function E1_plantForms(tc),          tc.check("E1"); end
        function E2_variantMatrix(tc),       tc.check("E2"); end
        function E3_sensorEffects(tc),       tc.check("E3"); end
    end

    methods (Test, TestTags = {'codegen','slow'})
        function codegenControllerAndPlant(tc)
            r = pmsm_codegen('Target',"both",'SIL',true,'StopTime',0.05);
            tc.addTeardown(@() pmsm_build_dictionary('FloatType','double'));
            % generated code must compile and agree with the Simulink models to single-precision round-off
            for tgt = ["controller","plant"]
                tc.verifyNotEmpty(r.(tgt).Files, tgt + ": code was generated");
                for s = r.(tgt).SIL
                    if s.MaxAbs > 0
                        tc.verifyLessThan(s.MaxAbsDiff/max(s.MaxAbs, 1), 5e-4, sprintf('%s SIL: %s', tgt, s.Name));
                    end
                end
            end
        end
    end
end
