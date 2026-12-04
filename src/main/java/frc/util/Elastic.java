// Copyright (c) 2023-2025 Gold87 and other Elastic contributors
// This software can be modified and/or shared under the terms
// defined by the Elastic license:
// https://github.com/Gold872/elastic-dashboard/blob/main/LICENSE

package frc.util;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StringTopic;

/**
 * Talks to the Elastic dashboard over NetworkTables. Trimmed down from Elastic's official helper to the only
 * feature the robot uses: switching the dashboard tab.
 */
public final class Elastic {
    private static final StringTopic selectedTabTopic =
            NetworkTableInstance.getDefault().getStringTopic("/Elastic/SelectedTab");
    private static final StringPublisher selectedTabPublisher =
            selectedTabTopic.publish(PubSubOption.keepDuplicates(true));

    private Elastic() {}

    /**
     * Switches the Elastic dashboard to the tab at the given index. Does nothing if there is no tab there.
     *
     * @param tabIndex the index of the tab to show (0 = first tab)
     */
    public static void selectTab(int tabIndex) {
        selectedTabPublisher.set(Integer.toString(tabIndex));
    }
}
