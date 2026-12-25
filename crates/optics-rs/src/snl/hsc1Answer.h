/*
 * Which text of the controller answers a command: for xiahsc.st and
 * xia_slit.st.
 */

%{
int validateResponse(char *out, char *in)
{
	int return_val;
	/* start with second char, since 1st isn't important */
	int k=1;

	if (strlen(in) == 0)
	{
		return_val = 0;
	}
	else
	{
		while (out[k] != ' ')
		{
			if (out[k] != in[k])
			{
				return_val = 0;
				break;
			}
			else
			{
				return_val = 1;
				k += 1;
			}
		}
	}

	return return_val;
}

/*
 * "in" is of the axis that "out" asks, and of the kind it asks for: after P two
 * numbers or BUSY, after R one. "%id P a b DONE;", "%id a b DONE;"
 * and "%id ERROR; n" answer no R.
 */
int isAnswer(char *out, char *in)
{
	int n, a, b;
	char word[40];

	/* validateResponse takes an ID that goes on after that of "out" too */
	if (!validateResponse(out, in) || in[strcspn(out, " ")] != ' ') return 0;
	n = sscanf(in, "%*s %39s %d %d", word, &a, &b);
	if (strstr(out, " R ")) return n == 2 && !strchr("PE-0123456789", word[0]);
	return n == 3 || (sscanf(in, "%*s %*s %39s", word) == 1 && !strcmp(word, "BUSY;"));
}

/* "in" refuses a command to the axis of "out": "%id ERROR; n" */
int isRefusal(char *out, char *in)
{
	char word[40];

	return validateResponse(out, in) && in[strcspn(out, " ")] == ' '
	       && sscanf(in, "%*s %39s", word) == 1 && !strcmp(word, "ERROR;");
}

}%
