using System;
using System.Collections.Generic;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Rendering;
using UnityEngine;

/// <summary>
/// Excludes GPU inference passes from the CPU-only Web player.
/// </summary>
internal sealed class InferenceShaderStripper : IPreprocessShaders, IPreprocessComputeShaders
{
    /// <summary>
    /// Remove unused variants before the render pipeline processes them.
    /// </summary>
    public int callbackOrder => -1;

    /// <summary>
    /// Strip only AI Inference shaders when building for the browser.
    /// </summary>
    public void OnProcessShader(Shader shader, ShaderSnippetData snippet, IList<ShaderCompilerData> data)
    {
        if (EditorUserBuildSettings.activeBuildTarget == BuildTarget.WebGL &&
            shader.name.StartsWith("Hidden/Sentis/", StringComparison.Ordinal))
        {
            data.Clear();
        }
    }

    /// <summary>
    /// The browser uses CPU workers and never dispatches inference compute kernels.
    /// </summary>
    public void OnProcessComputeShader(ComputeShader shader, string kernelName, IList<ShaderCompilerData> data)
    {
        if (EditorUserBuildSettings.activeBuildTarget == BuildTarget.WebGL &&
            AssetDatabase.GetAssetPath(shader).StartsWith("Packages/com.unity.ai.inference/", StringComparison.Ordinal))
        {
            data.Clear();
        }
    }
}