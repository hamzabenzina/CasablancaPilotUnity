using System;
using System.Collections;
using System.IO;
using CasablancaPilot;
using CasablancaPilot.EditorTools;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

namespace CasablancaPilot.EditorTests
{
    public class PilotCiPlayModeTest
    {
        [UnityTest]
        public IEnumerator BuildScene_RunPilotChecks_AndExportResult()
        {
            PilotSceneBuilder.CreateTestSceneForCi();

            yield return new EnterPlayMode();

            float deadline = Time.realtimeSinceStartup + 180f;
            PilotTestRunner runner = null;
            while (Time.realtimeSinceStartup < deadline)
            {
                runner = UnityEngine.Object.FindObjectOfType<PilotTestRunner>();
                if (runner != null && runner.Status != "IDLE" && runner.Status != "RUNNING")
                    break;
                yield return null;
            }

            bool passed = false;
            string detail;
            if (runner == null)
            {
                detail = "PilotTestRunner was not found in the generated scene.";
            }
            else if (runner.Result == null)
            {
                detail = "PilotTestRunner did not produce a result before the 180-second timeout.";
            }
            else
            {
                PilotTestResultDto result = runner.Result;
                passed = result.pass && result.status == "PASS";
                detail = result.summary ?? result.status ?? "No test summary was produced.";

                string projectRoot = Path.GetFullPath(Path.Combine(Application.dataPath, ".."));
                string outputDirectory = Path.Combine(projectRoot, "PilotCiArtifacts");
                Directory.CreateDirectory(outputDirectory);
                string outputPath = Path.Combine(outputDirectory, "pilot_test_result.json");
                if (!string.IsNullOrEmpty(result.result_file) && File.Exists(result.result_file))
                {
                    File.Copy(result.result_file, outputPath, true);
                }
                else
                {
                    File.WriteAllText(outputPath, JsonUtility.ToJson(result, true));
                    passed = false;
                    detail += " Result file was not present at the runner-reported path.";
                }
            }

            yield return new ExitPlayMode();
            Assert.IsTrue(passed, "Casablanca Pilot Play Mode test failed: " + detail);
        }
    }
}
