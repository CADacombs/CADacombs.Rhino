using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input.Custom;
using Rhino.UI;
using CADacombs.Core.Curves;

namespace CADacombs.Commands.Modeling.Curves
{
    public class SimplifyCrvCommand : Command
    {
        public SimplifyCrvCommand() { Instance = this; }
        public static SimplifyCrvCommand Instance { get; private set; }

        public override string EnglishName => "ccSimplifyCrv";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            SimplifyCrvOptions.Load(this.Settings);

            var go = new GetObject();
            go.SetCommandPrompt("Select curves to simplify");
            go.GeometryFilter = ObjectType.Curve;
            go.SubObjectSelect = false;
            go.GroupSelect = true;

            go.GetMultiple(1, 0);
            if (go.CommandResult() != Result.Success)
                return go.CommandResult();

            ObjRef[] objRefs = go.Objects();
            List<Curve> inputCurves = new List<Curve>();
            List<ObjRef> validRefs = new List<ObjRef>();

            foreach (var objRef in objRefs)
            {
                Curve c = objRef.Curve();
                if (c != null)
                {
                    inputCurves.Add(c);
                    validRefs.Add(objRef);
                }
            }

            if (inputCurves.Count == 0)
                return Result.Cancel;

            doc.Objects.UnselectAll();
            doc.Views.Redraw();

            var conduit = new SimplifyCrvConduit();
            conduit.Enabled = true;

            var dialog = new SimplifyCrvDialog(inputCurves, conduit);
            var parent = RhinoEtoApp.MainWindowForDocument(doc);

            dialog.ShowSemiModal(doc, parent);

            SimplifyCrvOptions.Save(this.Settings);

            conduit.Enabled = false;
            conduit.PreviewCurves = null;
            doc.Views.Redraw();

            if (!dialog.Result || !dialog.AnyOptionChecked || !dialog.HasChanges || dialog.ResultCurves == null)
            {
                if (dialog.ResultCurves != null)
                {
                    foreach (var rc in dialog.ResultCurves) rc?.Dispose();
                }
                return Result.Cancel;
            }

            int replacedCount = 0;
            for (int i = 0; i < validRefs.Count; i++)
            {
                if (i < dialog.ResultCurves.Count && dialog.ResultCurves[i] != null)
                {
                    if (doc.Objects.Replace(validRefs[i].ObjectId, dialog.ResultCurves[i]))
                    {
                        replacedCount++;
                    }
                    dialog.ResultCurves[i].Dispose();
                }
            }

            if (replacedCount > 0)
            {
                RhinoApp.WriteLine($"Successfully simplified {replacedCount} curve(s). Max Deviation: {dialog.MaxDeviation:E3}");
            }

            doc.Views.Redraw();
            return Result.Success;
        }
    }
}