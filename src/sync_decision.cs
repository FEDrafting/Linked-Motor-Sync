namespace LinkedMotorSync
{
    internal enum SyncAction
    {
        Verify,
        RepairStation,
        CommitController
    }

    internal static class SyncDecision
    {
        internal static SyncAction choose(bool station_matches, bool controller_matches)
        {
            SyncAction result = SyncAction.CommitController;
            if (controller_matches)
            {
                result = station_matches ? SyncAction.Verify : SyncAction.RepairStation;
            }
            Invariant.require((int)result >= (int)SyncAction.Verify, "Valid action lower bound.");
            Invariant.require((int)result <= (int)SyncAction.CommitController,
                "Valid action upper bound.");
            return result;
        }
    }
}
