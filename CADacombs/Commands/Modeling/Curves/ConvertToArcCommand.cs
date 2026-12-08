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
    public class ConvertToArcCommand : Command
    {
        public ConvertToArcCommand()
        {
            Instance = this;
        }

        public static ConvertToArcCommand Instance { get; private set; }

        public override string EnglishName => "ccConvertCrvToArc";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            using (var go = new GetObject())
            {
                go.SetCommandPrompt("Select curves to convert to Arc");
                go.GeometryFilter = ObjectType.Curve;

                // Custom filter to skip existing ArcCurves
                go.SetCustomGeometryFilter((rhObj, geom, compIdx) =>
                {
                    if (geom is BrepEdge edge)
                    {
                        using (var dup = edge.DuplicateCurve())
                            return !(dup is ArcCurve);
                    }
                    return !(geom is ArcCurve);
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

                    var optTolByRatio = new OptionToggle(ConvertToArcOptions.TolByRatio, "No", "Yes");
                    var optTolRatio = new OptionDouble(ConvertToArcOptions.TolRatio, true, 1.0);
                    var optDevTol = new OptionDouble(ConvertToArcOptions.DevTol, true, 0.0);
                    var optTanTol = new OptionDouble(ConvertToArcOptions.TanTol, true, 0.0);
                    var optMinLen = new OptionDouble(ConvertToArcOptions.MinNewCrvLen, true, 0.0);
                    var optMinArcBulge = new OptionDouble(ConvertToArcOptions.MinArcBulge, true, 0.0);
                    var optPolycurveMode = new OptionToggle(ConvertToArcOptions.PolycurveModeSegments, "Whole", "Segments");
                    var optDeleteInput = new OptionToggle(ConvertToArcOptions.DeleteInput, "No", "Yes");
                    var optEcho = new OptionToggle(ConvertToArcOptions.Echo, "No", "Yes");

                    int idxTolByRatio = go.AddOptionToggle("TolByRatio", ref optTolByRatio);

                    int idxTolRatio = 0;
                    int idxDevTol = 0;
                    int idxDevTolPresets = 0;

                    if (ConvertToArcOptions.TolByRatio)
                    {
                        idxTolRatio = go.AddOptionDouble("Ratio", ref optTolRatio);
                    }
                    else
                    {
                        idxDevTol = go.AddOptionDouble("DevTol", ref optDevTol);
                        idxDevTolPresets = go.AddOption("DevTolPresets");
                    }

                    int idxTanTol = go.AddOptionDouble("TanTol", ref optTanTol);
                    int idxMinLen = go.AddOptionDouble("MinArcLength", ref optMinLen);
                    int idxMinArcBulge = go.AddOptionDouble("MinArcBulge", ref optMinArcBulge);
                    int idxPolycurveMode = go.AddOptionToggle("PolycurveMode", ref optPolycurveMode);
                    int idxDeleteInput = go.AddOptionToggle("DeleteInput", ref optDeleteInput);
                    int idxEcho = go.AddOptionToggle("Echo", ref optEcho);

                    GetResult res = go.GetMultiple(1, 0);

                    if (res == GetResult.Cancel)
                        return Result.Cancel;

                    if (res == GetResult.Object)
                    {
                        ObjRef[] objRefs = go.Objects();
                        return ConvertToArcLogic.Execute(doc, objRefs);
                    }

                    if (res == GetResult.Number)
                    {
                        double num = go.Number();
                        if (ConvertToArcOptions.TolByRatio)
                        {
                            if (num >= 1.0)
                                ConvertToArcOptions.TolRatio = num;
                            else
                                RhinoApp.WriteLine("Ratio tolerance must be >= 1.0.");
                        }
                        else
                        {
                            if (num >= 0.0)
                                ConvertToArcOptions.DevTol = num;
                            else
                                RhinoApp.WriteLine("Deviation tolerance must be >= 0.");
                        }
                        continue;
                    }

                    if (res == GetResult.Option)
                    {
                        var e = go.Option();
                        if (e.Index == idxTolByRatio) ConvertToArcOptions.TolByRatio = optTolByRatio.CurrentValue;
                        else if (e.Index == idxTolRatio) ConvertToArcOptions.TolRatio = optTolRatio.CurrentValue;
                        else if (e.Index == idxDevTol) ConvertToArcOptions.DevTol = optDevTol.CurrentValue;
                        else if (e.Index == idxDevTolPresets)
                        {
                            if (CurveConvertUtils.RunDevTolPresetsMenu(doc, out double presetTol))
                                ConvertToArcOptions.DevTol = presetTol;
                        }
                        else if (e.Index == idxTanTol) ConvertToArcOptions.TanTol = optTanTol.CurrentValue;
                        else if (e.Index == idxMinLen) ConvertToArcOptions.MinNewCrvLen = optMinLen.CurrentValue;
                        else if (e.Index == idxMinArcBulge) ConvertToArcOptions.MinArcBulge = optMinArcBulge.CurrentValue;
                        else if (e.Index == idxPolycurveMode) ConvertToArcOptions.PolycurveModeSegments = optPolycurveMode.CurrentValue;
                        else if (e.Index == idxDeleteInput) ConvertToArcOptions.DeleteInput = optDeleteInput.CurrentValue;
                        else if (e.Index == idxEcho) ConvertToArcOptions.Echo = optEcho.CurrentValue;
                    }
                }
            }
        }
    }
}
