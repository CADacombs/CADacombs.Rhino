using System;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using CADacombs.Core.Curves;

namespace CADacombs.Commands.Modeling.Curves
{
    public class ConvertToLineCommand : Command
    {
        public ConvertToLineCommand()
        {
            Instance = this;
        }

        public static ConvertToLineCommand Instance { get; private set; }

        public override string EnglishName => "ccConvertCrvToLine";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            using (var go = new GetObject())
            {
                go.SetCommandPrompt("Select curves to convert to Line");
                go.GeometryFilter = ObjectType.Curve;

                // Custom filter to skip existing LineCurves
                go.SetCustomGeometryFilter((rhObj, geom, compIdx) =>
                {
                    if (geom is BrepEdge edge)
                    {
                        using (var dup = edge.DuplicateCurve())
                            return !(dup is LineCurve);
                    }
                    return !(geom is LineCurve);
                });

                go.EnablePreSelect(true, true);
                go.AlreadySelectedObjectSelect = true;
                go.DeselectAllBeforePostSelect = false;
                go.EnableClearObjectsOnEntry(false);
                go.EnableUnselectObjectsOnExit(false);
                go.AcceptNumber(true, true);

                while (true)
                {
                    go.ClearCommandOptions();

                    var optTolByRatio = new OptionToggle(ConvertToLineOptions.TolByRatio, "No", "Yes");
                    var optTolRatio = new OptionDouble(ConvertToLineOptions.TolRatio, true, 1.0);
                    var optDevTol = new OptionDouble(ConvertToLineOptions.DevTol, true, 0.0);
                    var optMinLen = new OptionDouble(ConvertToLineOptions.MinNewCrvLen, true, 0.0);
                    var optPolycurveMode = new OptionToggle(ConvertToLineOptions.PolycurveModeSegments, "Whole", "Segments");
                    var optArcs = new OptionToggle(ConvertToLineOptions.ProcessArcs, "No", "Yes");
                    var optDeleteInput = new OptionToggle(ConvertToLineOptions.DeleteInput, "No", "Yes");
                    var optEcho = new OptionToggle(ConvertToLineOptions.Echo, "No", "Yes");

                    int idxTolByRatio = go.AddOptionToggle("TolByRatio", ref optTolByRatio);

                    int idxTolRatio = 0;
                    int idxDevTol = 0;
                    int idxDevTolPresets = 0;

                    if (ConvertToLineOptions.TolByRatio)
                    {
                        idxTolRatio = go.AddOptionDouble("Ratio", ref optTolRatio);
                    }
                    else
                    {
                        idxDevTol = go.AddOptionDouble("DevTol", ref optDevTol);
                        idxDevTolPresets = go.AddOption("DevTolPresets");
                    }

                    int idxMinLen = go.AddOptionDouble("MinLineLength", ref optMinLen);
                    int idxPolycurveMode = go.AddOptionToggle("PolycurveMode", ref optPolycurveMode);
                    int idxArcs = go.AddOptionToggle("ProcessArcs", ref optArcs);
                    int idxDeleteInput = go.AddOptionToggle("DeleteInput", ref optDeleteInput);
                    int idxEcho = go.AddOptionToggle("Echo", ref optEcho);

                    GetResult res = go.GetMultiple(1, 0);

                    if (res == GetResult.Cancel)
                        return Result.Cancel;

                    if (res == GetResult.Object)
                    {
                        ObjRef[] objRefs = go.Objects();
                        return ConvertToLineLogic.Execute(doc, objRefs);
                    }

                    if (res == GetResult.Number)
                    {
                        double num = go.Number();
                        if (ConvertToLineOptions.TolByRatio)
                        {
                            if (num >= 1.0)
                                ConvertToLineOptions.TolRatio = num;
                            else
                                RhinoApp.WriteLine("Ratio tolerance must be >= 1.0.");
                        }
                        else
                        {
                            if (num >= 0.0)
                                ConvertToLineOptions.DevTol = num;
                            else
                                RhinoApp.WriteLine("Deviation tolerance must be >= 0.");
                        }
                        continue;
                    }

                    if (res == GetResult.Option)
                    {
                        var e = go.Option();
                        if (e.Index == idxTolByRatio) ConvertToLineOptions.TolByRatio = optTolByRatio.CurrentValue;
                        else if (e.Index == idxTolRatio) ConvertToLineOptions.TolRatio = optTolRatio.CurrentValue;
                        else if (e.Index == idxDevTol) ConvertToLineOptions.DevTol = optDevTol.CurrentValue;
                        else if (e.Index == idxDevTolPresets)
                        {
                            if (CurveConvertUtils.RunDevTolPresetsMenu(doc, out double presetTol))
                                ConvertToLineOptions.DevTol = presetTol;
                        }
                        else if (e.Index == idxMinLen) ConvertToLineOptions.MinNewCrvLen = optMinLen.CurrentValue;
                        else if (e.Index == idxPolycurveMode) ConvertToLineOptions.PolycurveModeSegments = optPolycurveMode.CurrentValue;
                        else if (e.Index == idxArcs) ConvertToLineOptions.ProcessArcs = optArcs.CurrentValue;
                        else if (e.Index == idxDeleteInput) ConvertToLineOptions.DeleteInput = optDeleteInput.CurrentValue;
                        else if (e.Index == idxEcho) ConvertToLineOptions.Echo = optEcho.CurrentValue;
                    }
                }
            }
        }
    }
}
